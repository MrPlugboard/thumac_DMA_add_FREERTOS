# BI303-Q3

## 串口触发蓝牙 OTA

串口 `OTA` 命令返回 `CMD PASS!` 后，应用等待已排队的串口数据发送完成，
写入 Nordic DFU 启动标志并复位。随后由 bootloader 广播和接收蓝牙升级包；
升级完成后再次复位并启动应用。此过程不在应用内启动 BLE，也不停止 FreeRTOS 调度器。
设备必须已烧录支持 `NRF_BL_DFU_ENTER_METHOD_GPREGRET` 的 bootloader。
若未检测到 MBR/UICR 中的 bootloader 地址，命令返回 `CMD FAIL!`，应用继续运行。
本仓库不包含 bootloader 镜像，首次验证应确认复位后出现 bootloader 广播。

## MATLAB 串口验证（RTOS v3）

当前固件的 UWB 空口数据率为 6.8 Mbps；在 `uwbLib/common.h` 定义 `LOW_BIT_RATE`
可切回 850 kbps。通信节点必须使用相同空口配置。串口速率仍为 460800 baud。
当前固件默认不发送诊断帧；如需诊断数据，将
`examples/ble_peripheral/ble_app_buttonless_dfu/main.c` 中的
`ENABLE_UART_DIAGNOSTIC_OUTPUT` 改为 `1` 并重新编译烧录。
任务计时默认关闭。在 `external/freertos/config/FreeRTOSConfig.h` 中将
`ENABLE_TASK_TIMING` 改为 `1` 后，同一 MATLAB 入口可解析 `0x39` 任务计时帧，并显示
PPS 每轮计算、其他任务处理和 Idle 占比。测量范围见 `TIMING_INVESTIGATION.md`。

在 MATLAB R2019b 或更新版本中打开 `thumac_DMA_UWB_apart_IMU_reading.m`，
只修改文件开头的 `source`（串口号，例如 `COM5`）和 `durationSeconds`（默认 30 秒），
然后点击 **运行**。脚本直接打印消息格式、丢帧和频率统计；解析结果保留在工作区
变量 `result` 中，无需输入命令。
脚本还会打印最后一帧 UWB 报文中的在线邻居数，以及采集期间每个邻居最近一次的距离、
角度、在有效 UWB 报文中的出现比例，以及距离/角度的均值、样本标准差、P10/P90 分位数。
距离从协议中的厘米换算为米。
`plotNeighbors` 默认开启，会显示散点分布、P10–P90 区间和均值±标准差，
并在原始 `.bin` 文件旁保存 `.bin.neighbors.png`。`result.neighbors` 保留每个邻居的
原始样本与统计结果。在线仅表示该邻居出现在最后一帧有效 UWB 报文中；
采集期间出现过、最后一帧未出现的邻居标记为 `seen earlier`。
图标题显示本机 ID，左侧显示邻居 ID。协议中的 `swarm_id` 当前固件未填充，
全为 0 时不在图表和终端输出中显示。
AoA 在当前 544 字节 UWB 报文中是有符号角度（约 −180° 到 180°）；
统计使用环形均值和相对均值折返后的角度差，因此 179° 与 −179° 相差 2°。
图中的角度散点也围绕各邻居的环形均值展开，便于看跨边界的分布。

采集使用 460800、8N1、无流控；原始字节和接收时间分别保存为当前目录下的
`thumac_capture_日期时间.bin` 和同名 `.bin.mat`。建议连续采集至少 30 秒，
程序会按实际采集时长报告有效 IMU/UWB 帧的平均频率，并统计完整 1 秒窗口中的
最小、平均、最大帧数及低于目标的窗口数（IMU 100 Hz，PPS LEGACY UWB 25 Hz）。离线重放时，
把文件开头的 `source` 改为 `.bin`、`.txt` 或 `.hex` 路径，再点击运行。
新采集的 `.bin.mat` 会自动提供时间信息；旧文件只有在确知采集时长时才填写
`fileDurationSeconds`，否则程序只检查消息格式。

`result.imu`、`result.uwb` 和 `result.diag` 是已解析的帧；`result.stats` 包含帧数、校验错误、坏长度/类型、
丢弃字节、末尾不完整帧，以及 IMU 8 位、UWB 5 位序号的跳号估计。先确认两种数据帧都有、
校验错误为 0，再转动板子检查 IMU 原始值变化，并用第二个 UWB 节点检查有效距离。
频率按成功解析且校验通过的帧计算；串口一次读取可能包含多帧，窗口时间是主机读取
完成的时间，适合看秒级持续性，不用于分析 10 ms 级抖动。旧 `.bin`/十六进制
文本若没有采集时长和时间元数据，只能检查格式；提供准确采集秒数后可算平均频率。
如果实际频率偏低，先看校验错误和序号跳号；如需固件内部计数，再打开诊断帧。
开启诊断帧后，固件每秒独立上报一帧 124 字节的二进制诊断包（类型 `0x38`，版本 2），不依赖 UWB 超帧完成。
同一个 MATLAB 入口会自动统计预定发射失败、接收超时、芯片中断排队时间、超帧完成数和
UART 丢帧，并打印异常秒。版本 2 额外记录 TIMER1 比较事件至处理入口的延迟、进入处理后
至调用定时发送的耗时、定时发送调用的耗时，以及失败的发送阶段（A1/A2/R1/D1）。
`result.diag` 中的计数从设备启动起累计；最长耗时和失败阶段掩码按每秒重置。
耗时使用 nRF52840 的 64 MHz CPU 周期计数器，日志发送在低优先级任务中完成。
MATLAB 入口兼容旧版 92 字节诊断帧；旧固件没有诊断帧时照常解析 IMU/UWB。
当前固件让 DW3000 芯片中断在 GPIOTE 中断内直接处理；
PPS 初始化由 `uwb_calc` 任务在启动时执行。之后该任务等待轮次通知，批量计算邻居的测距和 AoA。
若 UWB 帧率下降，可打开诊断帧检查 `timer_tx_failures` 和 `rx_timeouts`。
当前不再使用 UWB 事件队列，所以
`max_chip_queue_cycles` 和 `uwb_event_overflow` 固定为 0。
另需注意当前 `get_imu_data()` 在 `IMU_INTER_READ_MODE` 下每次最多上报一个 FIFO
样本；任务延迟导致 FIFO 积累多帧时，其余样本会被丢弃，这种损失不会表现为消息序号跳号。
采集结束时有少量 `incomplete_tail_bytes` 是正常的。UWB 的 `flex_raw` 可能表示
时间戳或双跳数据，`stamps` 只是按时间戳解释同一段字节。

主目录中 `thumac_DMA_UWB_apart_IMU_reading.m` 是唯一运行入口，其余 `.m` 文件是它调用的
解析、统计和绘图函数。无硬件解析自检在 `tests/thumac_parser_selftest.m`；
旧版带宽/分片示意图移至 `supports/simulations/protocol_draw.m`，不用于 RTOS v3 验证。

### 介绍
基于nRF52840 + GSUB0001(DW3000) 的AoA方案。3天线pdoa测角。
工程路径：\bi303-q3\examples\ble_peripheral\ble_app_buttonless_dfu\pca10056\s140\arm5_no_packs\Broadcast_Watch_Tag_nRF52840_v1.uvprojx

### 管教分配
|   管脚定义    |   官方开发板   |   BI303-Q3   |
| ------------- | ------------- | ------------- |
| DW_nRST | P1.08  | P1.01 |
| DW_SPICLK  | P1.15  | P1.02 |
| DW_SPIMISO  | P1.14  | P1.06 |
| DW_SPIMOSI  | P1.13  | P1.04 |
| DW_SPICSn  | P1.12  | P0.23 |
| DW_WKUP  | P1.11  | P1.05 |
| DW_IO7  | P0.04  | P0.21 |
| DW_IRQ  | P1.10  | P0.25 |
| RF_VC1  | ——  | P1.00 |
| RF_VC2  | ——  | P0.24 |

## 三天线模组串口数据上报格式

### UWB数据上报格式定义
```c
typedef struct 
{
    uint8 head1;
    uint8 head2;
    uint16 length;
    
    uint32 dev_id;

    struct
    {
        uint16  swarm_id;
        uint8   node_id;
        uint8   los_flag;
        int64 stamps[2];
    
        uint16  dist;
        int16   aoa;
        int16   pdoa1;
        int16   pdoa2;
    }    pair_meass[ 19 ]; 
	
    uint8 type;   // 0x32
    uint8 status;
    uint8 msg_cnt;
    uint8 crc;
}
```

#### 串口消息各字段说明
|   字段名称    |   字段长度   |   字段含义   |
| ------------- | ------------- | ------------- |
| head1 | 1字节  | 0xeb 帧头 |
| head2 | 1字节  | 0x90 帧头 |
| length | 2字节  | 540，以字节为单位的消息长度，不包含head1、head2、length字段 |
| dev_id | 4字节  | 自身节点编号 |
| pair_meass | 19×28字节  | 相对其他节点的测量值，预留19个位置。全零代表无效数据 |
| type  | 1字节  | 串口消息类型，对应UWB测量消息，固定为0x32 |
| status  | 1字节  | 串口消息状态 |
| msg_cnt  | 1字节  | 串口消息顺序编号 |
| crc  | 1字节  | 校验位，该字节等于length到msg_cnt所有字节累加和的低字节 |

#### pair_meas结构体各字段说明

|   字段名称    |   字段长度   |   字段含义   |
| ------------- | ------------- | ------------- |
| swarm_id | 2字节  | 相对测量节点的集群编号 |
| dev_id | 1字节  | 相对测量节点的集群内编号 |
| los_flag  | 1字节  | 保留 |
| stamps  | 16字节  | UWB数据帧收发时间戳，其中第一个8字节为对方节点在测向帧的发射时间戳，第二个8字节为自身节点在测向帧接收对方数据帧的接收时间戳 |
| dist  | 2字节  | 距离测量值，单位为厘米 |
| aoa  | 2字节  | 方位角测量值，单位为度 |
| pdoa1  | 2字节  | Reference天线-1号天线间，校准后的双天线相差测量值 |
| pdoa2  | 2字节  | Reference天线-2号天线间，校准后的双天线相差测量值 |

### IMU数据上报格式定义
```c
#pragma pack(1)
typedef struct
{
    uint8_t head1;
    uint8_t head2;
    uint16_t length;

	uint16_t raw_imu_stamp;
	int16_t raw_gyr_x;
	int16_t raw_gyr_y;
	int16_t raw_gyr_z;
	int16_t raw_acc_x;
	int16_t raw_acc_y;
	int16_t raw_acc_z;

    uint8_t type;
    uint8_t status;
    uint8_t msg_id;
    uint8_t crc;
};
#pragma pack()
```
#### 串口消息各字段说明
|   字段名称    |   字段长度   |   字段含义   |
| ------------- | ------------- | ------------- |
| head1 | 1字节  | 0xeb 帧头 |
| head2 | 1字节  | 0x90 帧头 |
| length | 2字节  | 18，以字节为单位的消息长度，不包含head1、head2、length字段 |
| raw_imu_stamp | 2字节  | imu内部时间戳 |
| raw_gyr_x | 2字节 | IMU x轴原始陀螺仪数据 |
| raw_gyr_y | 2字节 | IMU y轴原始陀螺仪数据 |
| raw_gyr_z | 2字节 | IMU z轴原始陀螺仪数据 |
| raw_acc_x | 2字节 | IMU x轴原始加速度计数据 |
| raw_acc_y | 2字节 | IMU y轴原始加速度计数据 |
| raw_acc_z | 2字节 | IMU z轴原始加速度计数据 |
| type  | 1字节  | 串口消息类型，对应UWB测量消息，固定为0x37 |
| status  | 1字节  | 串口消息状态 |
| msg_cnt  | 1字节  | 串口消息顺序编号，自增 |
| crc  | 1字节  | 校验位，该字节等于length到msg_cnt所有字节累加和的低字节 |
