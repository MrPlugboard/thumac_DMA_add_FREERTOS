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
static b_cmd_str_t cmd_str = {.pstr = B_CMD_END_STR, .i = 0, .flag = 0xff};

void b_cmd_reset(void)
{
    line_index = 0;
    cmd_str.i = 0;
    memset(b_cmd_mgr.line, 0, sizeof(b_cmd_mgr.line));
}

void b_cmd_put_char(const char ch)
{
    if (b_cmd_mgr.pf_outchar != NULL)
    {
        b_cmd_mgr.pf_outchar(ch);
    }
}

void b_cmd_put_str(const char *const str)
{
    const char *ptemp = str;
    if (b_cmd_mgr.pf_outchar != NULL)
    {
        while (*ptemp)
        {
            b_cmd_mgr.pf_outchar(*ptemp);
            ptemp++;
        }
    }
}

void b_cmd_init(b_cmd_t *cmds, void *cb)
{
    b_cmd_mgr.cmds = cmds;
    b_cmd_mgr.pf_outchar = (b_cmd_out_char_cb_t *)cb;
    b_cmd_reset();
}

static const b_cmd_t *b_cmd_get_next_cmd(const b_cmd_t *const addr)
{
    const b_cmd_t *ptr = (const b_cmd_t *)((char *)addr + sizeof(b_cmd_t));
    if (ptr->name != NULL)
    {
        return ptr;
    }
    return NULL;
}

uint8_t b_cmd_parse_str(b_cmd_str_t *str_t, uint8_t ch)
{
    if (str_t->pstr[str_t->i] == ch)
    {
        str_t->i++;
        if (str_t->pstr[str_t->i] == '\0')
        {
            str_t->i = 0;
            if (str_t->flag != 0xff)
            {
                line_index = 0;
            }
            return 1;
        }
    }
    else
    {
        str_t->i = (str_t->pstr[0] == ch) ? 1 : 0;
    }
    return 0;
}

#if (B_CMD_VAR_PRINT_EN != 0)
#include "stdio.h"
static void cmd_print_var_cb(uint8_t argc, char *argv[])
{
    uint8_t i = 0;
    uint8_t buf[128];
    for (i = 0; i < argc; i++)
    {
        sprintf((void *)buf, "argv[%d] = %s\r\n", i, argv[i]);
        b_cmd_put_str((void *)buf);
    }
}
#endif

void b_cmd_parse_char(uint8_t ch)
{
    uint8_t argc = 0;
    char *argv[B_CMD_ARGS_NUM_MAX + 1] = {0};
    b_cmd_t *cmds_ptr = b_cmd_mgr.cmds;
    b_cmd_mgr.line[line_index] = ch;

    if (b_cmd_parse_str(&cmd_str, ch))
    {
        uint8_t i = 0;
        uint8_t len = strlen(B_CMD_END_STR);
        if (line_index < sizeof(B_CMD_HEAD_STR) + 1 ||
            strncmp(b_cmd_mgr.line, B_CMD_HEAD_STR " ", sizeof(B_CMD_HEAD_STR)) != 0)
        {
            b_cmd_reset();
            return;
        }
        for (i = 0; i < len; i++)
        {
            b_cmd_mgr.line[line_index - i] = '\0';
        }
        argv[argc++] = &b_cmd_mgr.line[0];
        for (i = 0; i < line_index - 2; i++)
        {
            if (b_cmd_mgr.line[i] == ' ')
            {
                b_cmd_mgr.line[i] = '\0';
                if (b_cmd_mgr.line[i + 1] != ' ')
                {
                    argv[argc++] = &b_cmd_mgr.line[i + 1];
                }
            }
            if (argc > B_CMD_ARGS_NUM_MAX)
            {
                b_cmd_put_str("[Command parameter exceeded!!]\r\n");
                break;
            }
        }
        while (cmds_ptr != NULL)
        {
#ifdef B_CMD_HEAD_STR

            if (argc > 1 && strcmp(cmds_ptr->name, argv[1]) == 0)	// In case of some unexpected uart input - WM, 20231026.
            {
#if (B_CMD_VAR_PRINT_EN != 0)
                    cmd_print_var_cb(argc - 1, argv + 1);
#endif
                    if (cmds_ptr->cb(argc - 1, argv + 1) == B_CMD_RET_FAIL)
                    {
                        b_cmd_put_str(B_CMD_EXE_FAIL_STR);
                    }
                    else
                    {
                        b_cmd_put_str(B_CMD_EXE_SUCESS_STR);
                    }
                    break;
            }
#else
            if (strcmp(cmds_ptr->name, argv[0]) == 0)
            {
#if (B_CMD_VAR_PRINT_EN != 0)
                cmd_print_var_cb(argc, argv);
#endif
                if (cmds_ptr->cb(argc, argv) == B_CMD_RET_FAIL)
                {
                    b_cmd_put_str(B_CMD_EXE_FAIL_STR);
                }
                else
                {
                    b_cmd_put_str(B_CMD_EXE_SUCESS_STR);
                }
                break;
            }
#endif
            cmds_ptr = (b_cmd_t *)b_cmd_get_next_cmd(cmds_ptr);
            if (cmds_ptr == NULL)
            {
                b_cmd_put_str("[err cmd] ->\r\n");
#if (B_CMD_VAR_PRINT_EN != 0)
                cmd_print_var_cb(argc, argv);
#endif
                b_cmd_put_str("\r\n");
            }
        }
        line_index = 0;
    }
    else
    {
        if (line_index < B_CMD_LINE_CHAR_MAX - 1)
        {
            line_index++;
        }
        else
        {
            line_index = 0;
            b_cmd_put_str("[Command buffer exceeded!!]\r\n");
        }
    }
}
