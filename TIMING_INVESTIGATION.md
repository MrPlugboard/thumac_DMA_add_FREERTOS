# PPS MAC 的 FreeRTOS 任务计时

## 代码实际在哪里运行

| 入口 | 执行环境 | 当前测量范围 |
| --- | --- | --- |
| `uwb_calc_task`，优先级 5 | FreeRTOS | `pps_mac_task` 初始化，以及每次 `report_results` 的整轮测距、AoA 和结果整理 |
| `imu_task`，优先级 3 | FreeRTOS | 每次 `get_imu_data`，包含 IMU 读取和 UART 入队 |
| `uwb_report_task`，优先级 2 | FreeRTOS | 就绪时构造和发送 UWB 报告；不含 `vTaskDelay` |
| `uart_cmd_task`，优先级 1 | FreeRTOS | 每次命令处理循环；不含 `vTaskDelay` |
| GPIOTE / DW3000 回调 | 中断 | 仍在中断中运行，本分支不统计其耗时 |
| TIMER1 PPS 时隙回调 | 中断 | 轮次推进、延迟发射准备和计算任务通知 |
| Idle | FreeRTOS | 调度到 Idle 的累计周期 |

PPS 每轮 40 ms。完成所需的历史轮次后，定时器发出轮次通知，计算任务被唤醒并处理结果。`pps_calc` 每次调用对应一轮处理，稳态下预期约 25 次/s，耗时随参与计算的邻居和输出模式变化。

## 如何得到板上的数值

在 `external/freertos/config/FreeRTOSConfig.h` 中将 `ENABLE_TASK_TIMING` 改为 `1`，重新编译烧录后，使用 `thumac_DMA_UWB_apart_IMU_reading.m` 采集至少 30 秒。和 UWB 数据一同采集时使用 PPS 的 `LEGACY` 输出。任务计时默认关闭。

开启后，FreeRTOS 切入/切出钩子用 `DWT->CYCCNT` 累计运行周期，64 个周期对应 1 µs。固件每秒发送一帧 144 字节的二进制计时帧（`0x39`，版本 4），包含各处理段和 Idle 的启动以来累计值。MATLAB 兼容旧版计时帧，旧帧显示 `aoa`，PPS 帧显示 `pps_calc`。原始累计值保存在 `result.profile`。

每帧携带**上电以来的累计值**。MATLAB 默认采集 30 秒，采集结束后才统一输出结果：用本次采集中首、末两个有效快照的计数与总周期差，计算这段时间的加权平均耗时（`周期差 ÷ 调用次数差 ÷ 64`）。因此约 30 帧提供约 29 个相邻区间，程序会打印实际覆盖的秒数；不会把 30 个每秒平均值再简单平均。相邻快照的平均值保存在 `result.profile_window.slots.<名称>.interval_mean_us`，每次处理的最短/最长值仍是固件从上电开始累计的极值。

- 平均任务运行时间：`total_cycles / calls / 64` µs；`calls == 0` 时无样本。
- 最短 / 最长任务运行时间：`min_cycles / 64`、`max_cycles / 64` µs。
- `task_switched_calls`：测量区间内发生过 FreeRTOS 任务切换的调用次数；`task_switched_calls / calls` 是受任务切换影响的比例。
- Idle 占比取统计窗口内 Idle 累计周期的差值，再除以窗口时长。

这份统计排除了**其他 FreeRTOS 任务**占用的时间；任务切走后，运行周期暂停累计，切回来后继续。如果中断抢占任务又返回原任务，FreeRTOS 不发生任务切换，中断时间仍会计入该任务。本分支不额外统计中断，因此这里的数字是任务计算时间的上界，而非严格的纯算法 CPU 时间。`get_imu_data` 也包含 IMU 读取和 UART 入队，不只是数学运算。计时读数、钩子和每秒串口帧会增加少量开销。

轮次通知等待、信号量等待和 `vTaskDelay` 期间切走的时间不计入对应处理。测量 PendSV 上下文切换开销或验证 TIMER1 到发射的时隙余量，需要单独测量。

## 计数器回绕

`DWT->CYCCNT` 是 32 位，64 MHz 下约 67.1 秒回绕；每段任务运行时间按 32 位无符号差值计算，因此正常短片段跨越回绕也能计算。累计运行周期用 64 位保存。调用次数、发生任务切换的调用次数和 FreeRTOS tick 均为 32 位；例如 1024 Hz 的 tick 约 48.5 天回绕一次。MATLAB 对首末快照按 `2^32` 求差，30 秒采集窗口跨越这些回绕仍可统计；若采集期间设备重启，则只使用重启后的连续快照。单次任务连续运行超过 67.1 秒会使该段周期差失真，不属于预期的正常计算路径。

统计从上电开始累计，重新上电会清零。
