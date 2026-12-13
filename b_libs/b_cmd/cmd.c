/******************************************************************************
 * @brief    命令管理器
 * Change Logs:
 * Date           Author         Email                   Notes
 * 2023-06-06      子恒     3393018959@qq.com      Initial version
 *
 ******************************************************************************/

// todo:自定义分割字符
// todo:移植文档

#include "cmd.h"

static b_cmd_mgr_t b_cmd_mgr;
static uint8_t line_index = 0;

void b_cmd_put_str(const char *const str)
{
    if (b_cmd_mgr.output != NULL && str[0] != '\0') {
        b_cmd_mgr.output(str, strlen(str));
    }
}

void b_cmd_init(b_cmd_t *cmds, b_cmd_output_cb_t *output)
{
    line_index = 0;
    b_cmd_mgr.cmds = cmds;
    b_cmd_mgr.output = output;
    memset(b_cmd_mgr.line, 0, sizeof(b_cmd_mgr.line));
}

static void dispatch_line(char *line)
{
    char *argv[B_CMD_ARGS_NUM_MAX];
    uint8_t argc = 0;
    const size_t prefix_len = sizeof(B_CMD_HEAD_STR) - 1U;

    if (strncmp(line, B_CMD_HEAD_STR, prefix_len) != 0) {
        b_cmd_put_str("ERROR:INVALID_CMD\r\n");
        return;
    }
    line += prefix_len;
    argv[argc++] = line;
    char *end = line + strcspn(line, "= \t");
    const uint8_t query = end > line && end[-1] == '?';
    const uint8_t assignment = *end == '=';
    if (*end != '\0') *end++ = '\0';

    while (*end != '\0') {
        end += strspn(end, " \t");
        if (*end == '\0') break;
        if (argc == B_CMD_ARGS_NUM_MAX) {
            b_cmd_put_str("ERROR:INVALID_PARAM\r\n");
            return;
        }
        argv[argc++] = end;
        end += strcspn(end, " \t");
        if (*end != '\0') *end++ = '\0';
    }
    if ((assignment && argc == 1U) || (query && (assignment || argc != 1U))) {
        b_cmd_put_str("ERROR:INVALID_PARAM\r\n");
        return;
    }

    for (const b_cmd_t *cmd = b_cmd_mgr.cmds; cmd != NULL && cmd->name != NULL; ++cmd) {
        if (strcmp(cmd->name, argv[0]) != 0) continue;
        const uint8_t result = cmd->cb(argc, argv);
        if (query) {
            if (result != B_CMD_RET_PASS) b_cmd_put_str("ERROR:QUERY_FAILED\r\n");
        } else {
            b_cmd_put_str(result == B_CMD_RET_PASS ? B_CMD_EXE_SUCESS_STR : B_CMD_EXE_FAIL_STR);
        }
        return;
    }
    b_cmd_put_str("ERROR:UNSUPPORTED\r\n");
}

void b_cmd_parse_char(uint8_t ch)
{
    static uint8_t discard_line;

    if (ch == '\r' || ch == '\n') {
        if (!discard_line && line_index != 0U) {
            b_cmd_mgr.line[line_index] = '\0';
            dispatch_line(b_cmd_mgr.line);
        }
        line_index = 0;
        discard_line = 0;
    } else if (!discard_line) {
        if (line_index == sizeof(b_cmd_mgr.line) - 1U || ch == '\0') {
            discard_line = 1;
            b_cmd_put_str("ERROR:INVALID_LINE\r\n");
        } else {
            b_cmd_mgr.line[line_index++] = (char)ch;
        }
    }
}
