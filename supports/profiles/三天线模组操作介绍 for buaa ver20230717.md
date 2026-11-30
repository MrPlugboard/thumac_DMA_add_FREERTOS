## 三天线模组串口数据上报格式

数据上报格式定义如下：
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
| stamps  | 16字节  | UWB数据帧收发时间戳，目前暂时保留 |
| dist  | 2字节  | 距离测量值，单位为厘米 |
| aoa  | 2字节  | 方位角测量值，单位为度 |
| pdoa1  | 2字节  | Reference天线-1号天线间，校准后的双天线相差测量值 |
| pdoa2  | 2字节  | Reference天线-2号天线间，校准后的双天线相差测量值 |

### 三天线模组串口指令下发
通过串口可对模组的DevID、蓝牙SN号、PDOA校准值、射频通道延时参数进行配置。配置下去的参数会保存在flash的文件系统中，并在下一次启动后完成读取。在115200波特率下，模组支持如下指令格式：

```
$CFG DEVICEID 1 //配置模组DevID=1
$CFG SN 539059000201 //配置模组蓝牙SN号=539059000201
$CFG PDOA 5057 6922 0 //配置模组三个PDOA校准值分别为5057、6922、0
$CFG RANGECOEF 16422 //配置模组射频通道延时参数为16422
```

如图，需要注意波特率和加回车换行符。

![123](./UART%20COMMAND.JPG)

### ROS层配置操作
ROS层负责将模组的原始串口上报数据转换成ROS topic提供给上层应用。ROS层的安装步骤如下。
- 将ins_driver目录及其下的文件放置于catkin_ws/src/目录下。
![](./ubuntu_ros_layer_install/1.png)

- 在catkin_ws目录下，通过命令行编译工程。
![](./ubuntu_ros_layer_install/2.png)

- 编译通过后，通过roslaunch启动模组串口数据打包转发节点。
![](./ubuntu_ros_layer_install/3.png)

- 在该节点所发的topic中，uwb_aoa对应于模组相对于其他模组所测量得到的距离和来向信息。
![](./ubuntu_ros_layer_install/4.png)

uwb_aoa topic中的数据格式如下。
```c
Header          header
int64           utime
uint32          dev_id  //节点自身的DevID
PairMeass[19]   pair_meass
uint8           status
uint8           msg_cnt //消息顺序编号
```
其中，PairMeass为PairMeas结构体数组，PairMeas结构体的格式如下。
```c
uint16          swarm_id;
uint8           node_id;    //相对测量的模组的DevID
uint8           los_flag;
int64           stamps[2];

uint16          dist;   //厘米为单位的距离
int16           aoa;    //度为单位的来向角
int16           pdoa1;
int16           pdoa2;
```