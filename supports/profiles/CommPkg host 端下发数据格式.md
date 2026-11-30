### RandRgrsp CommPkg host 端下发数据格式定义

```c++
typedef struct
{
    uint8 head1;    // 0xeb
    uint8 head2;    // 0x90
    uint16 length;  // length 后的字节数
    uint8 target_dev_id;    // 定义该帧消息将送往何处
    uint8 data[ length - 2 ];   // 两个字节分别对应 target_dev_id 和 crc
    uint8 crc;      // 从 length 开始逐个字节累和
};
```

