# BI303-Q3

## 串口触发蓝牙 OTA

串口 `OTA` 命令返回 `CMD PASS!` 后，应用等待已排队的串口数据发送完成，
写入 Nordic DFU 启动标志并复位。随后由 bootloader 广播和接收蓝牙升级包；
升级完成后再次复位并启动应用。此过程不在应用内启动 BLE，也不停止 FreeRTOS 调度器。
设备必须已烧录支持 `NRF_BL_DFU_ENTER_METHOD_GPREGRET` 的 bootloader。
若未检测到 MBR/UICR 中的 bootloader 地址，命令返回 `CMD FAIL!`，应用继续运行。
首次验证应确认复位后出现 bootloader 广播。

## 发布固件

在 Keil 中分别编译 THUMAC 应用和 `examples/dfu/secure_bootloader/pca10056_s140_ble/arm5_no_packs`
下的 BLE bootloader。Keil 工程和 `.uvoptx` 随源码提交，项目的 `_build` 目录留在本地。
安装 Nordic `nrfutil`（支持 `pkg` 和 `settings` 子命令）和 `mergehex`，将 `THUMAC_DFU_KEY`
设置为仓库外的签名私钥绝对路径，再从仓库根目录运行：

```powershell
./build_factory_hex.cmd v1.2.0 2
```

第二个参数是写入 Nordic DFU 包和 settings 的应用版本整数。发布新固件时按板端升级策略递增；
现有 bootloader 的版本默认使用 1，可用 `--bootloader-version` 指定。
将 `output/firmware/v1.2.0/` 下的应用 HEX、工厂 HEX、已签名 OTA ZIP 和 `SHA256SUMS.txt`
作为同一个 Git 标签对应的 GitHub Release 附件上传。打包脚本拒绝覆盖已有版本目录。
只需要手机 OTA 包时可执行 `supports/ble_programming/dfu.bat v1.2.0 2`，
输出到 `output/firmware/v1.2.0-ota/`。

## TDMA 组网诊断

当前双节点测试固件上电开启时间戳矩阵和 TDMA 发射诊断，其他数据输出沿用保存的设置。串口开关独立设置，命令以 CRLF 结束，
省略 `ON` 或 `OFF` 可查询状态。
`AT+STATUS` 一次读取当前节点 ID、SN、各输出开关、UWB 格式和距离校准系数。
`AT+LIST` 列出固件注册的全部串口命令。


命令以 `AT+` 开头，行尾接受 CR、LF 或 CRLF。原有单项命令的参数可以用空格分隔，
首个参数也可以用等号引入，例如 `AT+DEVICEID=2` 与 `AT+DEVICEID 2`。
单项命令继续返回 `CMD PASS!` / `CMD FAIL!`。

| 只读查询 | 返回内容 |
| --- | --- |
| `AT+MACCFG?` | 角色、时隙长度和数量、帧与分簇配置及本机 ID。 |
| `AT+PHYCFG?` | DW3000 的速率、前导码长度、信道和天线切换状态。 |
| `AT+ALGOCFG?` | TDMA/同步配置及测量、矩阵、IMU、诊断和任务计时等输出状态。 |

配置查询返回一行 `+MACCFG:`、`+PHYCFG:` 或 `+ALGOCFG:`。字段值 `NA` 表示
THUMAC 没有与 application_demo 同义的独立配置项。
`AT+ALGOCFG?` 使用 `TDMA=1` 标识已经启用时隙调度。串口二进制上报沿用现有帧格式。

使用 `AT+MACCFG=LOCAL_ID=12,SLOT_US=3000` 一次保存本机编号和时隙长度。
可以只传其中一项，其余配置沿用当前值。节点 ID 范围为 1–16，6.8 Mbps 固件的时隙长度
范围为 2500–6000 µs（默认 2500 µs），850 kbps 构建使用 6000 µs。命令校验所有字段后才写入
nRF52840 片内 Flash 的 LittleFS 配置文件，并回读确认。配置发生变化时板子返回
`CMD PASS!` 并重启，重启后用 `AT+MACCFG?` 核对。原有 `AT+DEVICEID` 命令仍可使用。
组网节点必须使用相同的时隙长度。每轮仍有 16 个时隙，UWB 上报目标为
`1e6 / (16 × SLOT_US)` Hz。MATLAB 脚本的 `slotUs` 里填写本次采集实际使用的时隙长度。

| 命令 | 默认 | 输出 |
| --- | --- | --- |
| `AT+MATRIXOUT ON\|OFF` | ON | `0x3C` 时间戳矩阵 |
| `AT+IMUOUT ON\|OFF` | OFF | IMU 数据 |
| `AT+UWBOUT ON\|OFF` | OFF | UWB 距离、AoA 和邻居结果 |
| `AT+TASKTIMING ON\|OFF` | OFF | 每秒一帧 FreeRTOS 计时和 Idle 统计 |
| `AT+DIAGOUT ON\|OFF` | ON | 每秒一帧 TDMA 调度和发射诊断 |

三个数据输出开关立即生效并保存到闪存。诊断开关立即生效，重启后恢复为开启。任务计时设置保存后自动重启，以便统计
启动和运行期间的耗时。升级读取旧版设置时保留节点 ID，输出和计时采用上表默认值。


用独立开关选择输出。仅采集矩阵时发 `AT+MATRIXOUT=ON`、`AT+IMUOUT=OFF`、`AT+UWBOUT=OFF`。
仅采集测距测角时发 `AT+MATRIXOUT=OFF`、`AT+IMUOUT=OFF`、`AT+UWBOUT=ON`，并按需关闭诊断和计时。

其余设备命令可用 `AT+LIST` 查询。常用语法如下。

| 用途 | 查询 | 设置或操作 |
| --- | --- | --- |
| 节点 ID | `AT+DEVICEID` | `AT+DEVICEID=2`，保存并重启，ID 范围 1–16 |
| SN、软件版本 | `AT+SN`、`AT+SW` | `AT+SN=<12 位数字>`，保存 SN 后立即生效 |
| 测距和测角校准 | `AT+RANGECOEF`、`AT+PDOA`、`AT+AOACOEF`、`AT+AOAOFFSET` | 原命令名加参数，分别为 1、3、36、1 个值，多值用空格分隔 |
| 姿态 | `AT+POSE` | `AT+POSE=STATIC`、`AT+POSE=DYNAMIC` 或传入位置与姿态共 6 个值 |
| 当前运行状态 | `AT+STATUS` | — |
| 蓝牙升级 | — | `AT+OTA` |

`0x3C` 串口格式沿用 application 的 16×16 个基站 TX/RX 时间戳和 16 个本机 RX
时间戳结构，缺失值为 0，矩阵坐标为节点 ID 对应的时隙。以 460800 8N1 上报。
矩阵单独开启时每三个 40 ms 超帧发两份，平均约 16.7 Hz。
与 UWB 结果同时开启时每三个超帧发一份，平均约 8.3 Hz，为测量报文留出带宽。

运行 `thumac_DMA_UWB_apart_IMU_reading.m` 之前，在开头设置 `source` 和
`expectedNodeIds`（包含本机在内的实际节点 ID）。
当前双节点复测已填入 `[8 11]`，测试其他节点时调整 ID 和数量。
脚本在 `result.matrix` 保留原始矩阵，在 `result.matrix_quality` 保存
各节点本机收包率、有向链路覆盖率和完整帧数。热图的行是接收节点，列是发射节点。
远端接收节点的广播没收到时，该行在这一帧不可观测；热图以可观测行数为分母。
完整帧统计要求预期节点的 TX、本机 RX 和每方向的链路时间戳齐全。
矩阵序号跳号单独统计，方便与空口时间戳缺失对照。

## THUMAC 串口工作台

Windows 上双击 `supports/thumac_monitor.cmd`，也可在仓库根目录运行
`python -m supports.thumac_monitor`。需要 Python（含 Tkinter）和 `pyserial`。
先关闭占用目标 COM 口的 MATLAB 或串口助手，再在左侧选择与板端一致的波特率并连接。
默认 460800、8N1、无流控。波特率用于新连接，已连接的串口需要断开重连才能应用。

- **配置查询**覆盖运行状态、MAC、PHY、算法、设备信息和校准查询，也可保存节点 ID、时隙长度和 12 位数字 SN。
  SN 保存后自动回读。已设置的 SN 在重启和更改节点 ID 后继续使用。
  每次查询的回复用逗号排成一行，
  可清空当前串口的查询记录。顶部「命令列表」显示固件注册的命令和中文用途。
  UWB、时间戳、IMU、诊断及任务计时的开关显示板端回读状态。
  空口图按 MAC 回读排列簇、帧、子帧和时隙，高亮本机发射时隙。
  同一区域可切换查看 UWB 测量、IMU、组网诊断和任务计时的串口帧结构。
  任务计时设置变化会导致板子重启。
- **测距与测角**按 3、10、30 或 60 秒滚动刷新距离中位数和方位角圆均值。
  每格附标准差与有效率，有效率按观测端实际收到的 UWB 上报帧数计算。
  每接入一个节点可获得它的观测行，查看所有方向需接入各节点的串口。
- **测距与测角实时图像**按所选串口绘制本机到各目标节点的距离和方位角，默认显示最近 10 秒，
  可选 3、10、30 或 60 秒。「叠加总览」共用纵轴，「链路子图」为每条链路独立缩放纵轴，
  通过目标节点开关任意选择链路。每页最多显示 15 个开关，最多同时开启 3 条链路；
  点击开启第 4 条时会提示超限。
  「细节缩放」按窗口内第 5 到第 95 百分位设置纵轴，
  以边缘三角标出超出图面范围的样本，关闭后可查看完整幅度。
  逐链路统计窗口内全部有效样本的均值、中位数和样本标准差。
  方位角使用圆均值，中位数和标准差基于相对圆均值折回 ±180° 后的偏差。
  「清空并重新收集」从当前时刻重新累计所选串口的实时图及统计。
- **IMU**显示三轴趋势。**时间戳矩阵**按所选串口显示最近一帧矩阵，行是 RX、列是 TX，对角线为发射时间戳。
- **组网诊断、网络连通性和任务计时**分别显示诊断计数增量、观测链路矩阵和任务计时条形图。
  连通性取各观测节点的最新帧，任务计时按相邻两帧累积计数的差值计算。
  暂停只冻结当前页面的帧显示，数据采集继续运行。
- **OTA升级**通过选中的串口发送 `AT+OTA`，显示板端确认。使用电脑蓝牙升级时，在工作台所用
  Python 环境运行 `python -m pip install bleak==0.22.3`。设备进入 DFU 后点击「扫描 DFU 设备」，
  按蓝牙地址选择目标，再选 Release 里的签名 Nordic application ZIP
  并点击「开始蓝牙升级」。电脑蓝牙适配器直接通过 BLE 传包。板端仍使用原 bootloader 校验签名；
  页面显示传输进度和最终确认。「检查蓝牙连接」单独列出 Windows 当前已建立的 BLE 连接。
- **调试器升级**通过 SEGGER J-Link Commander 和 SWD 将所选 Intel HEX 烧录至 nRF52840，
  先枚举 USB 探头，再执行 `loadfile` 写入并校验，成功后复位并运行目标。详细输出随执行过程更新，
  连接多个调试器时须填目标 J-Link 序列号。

## UART 传感器输入压测

PC 端可用现有 USB 串口向板上发送模拟传感器数据。Python 需安装 `pyserial`。

```powershell
python supports/uart_rx_bench.py COM6 --seconds 5 --case 32:1000 --case 544:25 --case 128:0
```

每个用例为“总帧字节数:帧率”。帧率为 0 时尽量打满 UART。帧结构为
`EB 90 + uint16 小端长度 + uint32 小端测试序号 + 模拟数据 + 类型 0x3D + 状态 1 + 序号低字节 + 校验和`。
长度计入帧尾，从长度的第一个字节到校验和之前按模 256 求和。测试总帧长为 12–2048 字节。

脚本通过 `AT+RXTEST=ON` 开启并清空统计，`AT+RXTEST?` 查询完整帧、校验与序号错误及 RX 环形缓冲丢字节数，
结束时发送 `AT+RXTEST=OFF`。上电时压测入口默认关闭。压测使用现有 DMA、环形缓冲与 FreeRTOS 串口任务，
校验完即消费测试数据。结果覆盖收取和解析能力，实际传感器算法和数据存储的开销另行实测。

## MATLAB 串口验证（RTOS v3）

当前固件的 UWB 空口数据率为 6.8 Mbps；在 `uwbLib/common.h` 定义 `LOW_BIT_RATE`
可切回 850 kbps。通信节点必须使用相同空口配置。串口速率仍为 460800 baud。
发送 `AT+DEVICEID 15` 可将 TDMA 节点 ID 设为 15，支持整数 1–16。
SN 由生效的节点 ID 自动生成，例如 ID 2 对应 `540119000002`，ID 11 对应
`540119000011`。使用 `AT+SN` 查询 SN。
节点 ID 写入成功后会返回 `CMD PASS!` 并自动重启。开启任务计时后，同一 MATLAB 入口会显示 TDMA 处理、其他任务处理
和 Idle 占比。测量范围见 `TIMING_INVESTIGATION.md`。

在 MATLAB R2019b 或更新版本中打开 `thumac_DMA_UWB_apart_IMU_reading.m`，
只修改文件开头的 `source`（串口号，例如 `COM5`）和 `durationSeconds`（默认 30 秒），
然后点击 **运行**。脚本直接打印消息格式、丢帧和频率统计；解析结果保留在工作区
变量 `result` 中，无需输入命令。
脚本还会打印最后一帧 UWB 报文中的在线邻居数，以及采集期间每个邻居最近一次的距离、
角度、在有效 UWB 报文中的出现比例，以及距离/角度的均值、样本标准差、P10/P90 分位数。
距离从协议中的厘米换算为米。
`plotNeighbors` 默认开启，会显示散点分布、P10–P90 区间和均值±标准差，
并在 `output/matlab/` 保存 `.bin.neighbors.png`。`result.neighbors` 保留每个邻居的
原始样本与统计结果。在线仅表示该邻居出现在最后一帧有效 UWB 报文中；
采集期间出现过、最后一帧未出现的邻居标记为 `seen earlier`。
图标题显示本机 ID，左侧显示邻居 ID。协议中的 `swarm_id` 当前固件未填充，
全为 0 时不在图表和终端输出中显示。
AoA 在当前 544 字节 UWB 报文中是有符号角度（约 −180° 到 180°）；
统计使用环形均值和相对均值折返后的角度差，因此 179° 与 −179° 相差 2°。
图中的角度散点也围绕各邻居的环形均值展开，便于看跨边界的分布。

采集使用 460800、8N1、无流控；原始字节和接收时间分别保存为 `output/matlab/` 下的
`thumac_capture_日期时间.bin` 和同名 `.bin.mat`。建议连续采集至少 30 秒，
程序会按实际采集时长报告有效 IMU/UWB 帧的平均频率，并统计完整 1 秒窗口中的
最小、平均、最大帧数及低于目标的窗口数（IMU 100 Hz，TDMA 二进制 UWB 25 Hz）。离线重放时，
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
当前测试固件上电后每秒上报一帧 172 字节的 `0x38` 版本 3 诊断包。
双节点测试可在 11 号同时打开 MATRIXOUT 和 DIAGOUT，观察本机时隙数、同步门限拒绝、
提前量不合格、RX 状态占用、发射启动失败和 DW3000 TX 完成次数。
同一个 MATLAB 入口会自动统计预定发射失败、接收超时、芯片中断排队时间、超帧完成数和
UART 丢帧，并打印异常秒。版本 2 额外记录 TIMER1 比较事件至处理入口的延迟、进入处理后
至调用定时发送的耗时、定时发送调用的耗时，以及失败的发送阶段（A1/A2/R1/D1）。
`result.diag` 中的计数从设备启动起累计；最长耗时和失败阶段掩码按每秒重置。
耗时使用 nRF52840 的 64 MHz CPU 周期计数器，日志发送在低优先级任务中完成。
MATLAB 入口兼容旧版 92 字节诊断帧；旧固件没有诊断帧时照常解析 IMU/UWB。
当前固件让 DW3000 芯片中断在 GPIOTE 中断内直接处理；
TDMA 初始化由 `uwb_calc` 任务在启动时执行。之后该任务等待轮次通知，批量计算邻居的测距和 AoA。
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
