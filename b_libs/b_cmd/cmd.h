
/******************************************************************************
 * @brief    命令管理器
 * Change Logs:
 * Date           Author         Email                   Notes
 * 2023-06-06      子恒     3393018959@qq.com      Initial version
 *
 ******************************************************************************/
#ifndef __CMD_H__
#define __CMD_H__

#include "string.h"
#include "stdint.h"

// 命令回调函数执行成功返回值
#define B_CMD_RET_PASS 0

// 命令回调函数执行失败返回值
#define B_CMD_RET_FAIL !B_CMD_RET_PASS

// 定义命令帧头分割符
#define B_CMD_HEAD_STR "AT+"

// 一行命令缓存大小
#define B_CMD_LINE_CHAR_MAX 256

// 最大命令参数个数
#define B_CMD_ARGS_NUM_MAX 40u

// 执行成功响应输出
#define B_CMD_EXE_SUCESS_STR "CMD PASS!\r\n"

// 执行失败响应输出
#define B_CMD_EXE_FAIL_STR "CMD FAIL!\r\n"

/* 输出字符回调函数 */
typedef void b_cmd_output_cb_t(const char *data, size_t len);

/* 命令执行回调函数 */
// argc：命令字串个数<不包括命令帧头>
// argv: 指针数组，指向分割后的命令字串。例argv[0]指向第一个命令子串
typedef uint8_t b_cmd_cb_t(uint8_t argc, char *argv[]);

/* 命令结构定义 */
typedef struct b_cmd_t
{
    char *name;     /* 命令名 */
    b_cmd_cb_t *cb; /* 命令执行函数 */
} b_cmd_t;

/* cmd管理器 */
typedef struct
{
    b_cmd_t *cmds;                   /*指向命令表*/
    char line[B_CMD_LINE_CHAR_MAX];  /* 一行字符串存储 */
    b_cmd_output_cb_t *output; /* 输出字符回调函数 */
} b_cmd_mgr_t;

// 初始化命令管理器
// cmds：命令管理器数组<最后一个成员必须为NULL>
// cb：打印一个字符<内置响应信息输出，可以为NULL>
extern void b_cmd_init(b_cmd_t *cmds, b_cmd_output_cb_t *output);

// 获取单个字符输入
extern void b_cmd_parse_char(uint8_t ch);

extern void b_cmd_put_str(const char *const str);

#endif
