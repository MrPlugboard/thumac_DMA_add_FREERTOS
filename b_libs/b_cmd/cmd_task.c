#include "cmd_task.h"
#include "uart.h"
#include "common.h"
// #include "port_fs.h"
#include "user_ble_api.h"
#include "thuwb_platform.h"
#include "../../uwbLib/chip/thuwb_chip.h"
#include "tdma_mac_firmware.h"
#include "tdma_mac_core.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdlib.h>


// Main consumes this ring; UART/TIMER interrupts only append complete DMA spans.
uint8_t cmds_buff[2048];
ring_buf_t uart_ring_buf;
static volatile uint8_t ota_requested;
static uint8_t config_reset_requested;
static uint8_t active_device_id;
#define TDMA_CONFIG_MAX_SLOT_US 6000U
#ifdef LOW_BIT_RATE
#define TDMA_CONFIG_MIN_SLOT_US 6000U /* Allow room for the 850 kbps frame and TX preparation. */
#else
#define TDMA_CONFIG_MIN_SLOT_US TDMA_MAC_SLOT_US
#endif
static uint16_t active_slot_us = TDMA_CONFIG_MIN_SLOT_US;
uint8_t thumac_task_timing_enabled;
/* Start TDMA TX diagnostics on boot for the 8/11 bench test. */
#define THUMAC_BOOT_DIAG THUMAC_UART_DIAG
volatile uint8_t thumac_uart_outputs = THUMAC_UART_MATRIX | THUMAC_BOOT_DIAG;

#define THUMAC_UART_SAVED_FLAGS (THUMAC_UART_MATRIX | THUMAC_UART_IMU | \
                                 THUMAC_UART_UWB)
#define THUMAC_UART_LEGACY_CSV 0x08U /* Accepted in old settings and masked out on load. */
static const char boot_settings_path[] = "boot_settings_v1.bin";
static const char device_sn_path[] = "device_sn_v1.bin";
#define DEVICE_SN_LENGTH 12U
uint8_t software[60] = "SOFTWARE VERSION a-t-nRF52840-000.01.04-dev-bi303\r\n";

extern thuwb_platform_filesystem_t thuwb_platform_filesystem;
extern thuwb_platform_host_port_t thuwb_platform_host_port;

/* Factory nominal antenna-delay coefficient for the BI303-Q3. */
#define DEFAULT_RANGE_COEF 16412
uwb_config_t uwb_config = {.rangeCoef = DEFAULT_RANGE_COEF};

void read_uwb_config(void)
{
    char active_sn[sizeof(uwb_config.SN)];
	thuwb_platform_file_t fp = thuwb_platform_filesystem.fopen( "uwb_config.txt", THUWB_PLATFORM_FILE_RDWR | THUWB_PLATFORM_FILE_CREATE );
    memcpy(active_sn, uwb_config.SN, sizeof(active_sn));
    int32_t bytes = thuwb_platform_filesystem.fread(fp, (uint8 *)&uwb_config,
                                                  sizeof(uwb_config));
    thuwb_platform_filesystem.fclose(fp);
    if (bytes >= 0 && (size_t)bytes < offsetof(uwb_config_t, rangeCoef) +
                                      sizeof(uwb_config.rangeCoef))
        uwb_config.rangeCoef = DEFAULT_RANGE_COEF;
    /* Keep the ID and SN selected at startup when reloading legacy settings. */
    if (active_device_id != 0) {
        uwb_config.id = active_device_id;
        memcpy(uwb_config.SN, active_sn, sizeof(active_sn));
    }
}

void wirte_uwb_config(void)
{
    thuwb_platform_file_t fp = thuwb_platform_filesystem.fopen( "uwb_config.txt", THUWB_PLATFORM_FILE_RDWR | THUWB_PLATFORM_FILE_CREATE );
    thuwb_platform_filesystem.fwrite( fp, ( uint8* )&uwb_config, sizeof( uwb_config_t ) );
    thuwb_platform_filesystem.fclose( fp );
}

static uint8_t valid_slot_us(uint32_t slot_us)
{
    return slot_us >= TDMA_CONFIG_MIN_SLOT_US && slot_us <= TDMA_CONFIG_MAX_SLOT_US;
}

uint16_t cmd_tdma_slot_us(void)
{
    return active_slot_us;
}

static uint8_t valid_device_sn(const char *sn, size_t size)
{
    if (size != DEVICE_SN_LENGTH) return 0;
    for (size_t i = 0; i < size; ++i) {
        if (sn[i] < '0' || sn[i] > '9') return 0;
    }
    return 1;
}

static void load_device_sn(void)
{
    char stored[DEVICE_SN_LENGTH + 1] = {0};
    thuwb_platform_file_t file = thuwb_platform_filesystem.fopen(
        device_sn_path, THUWB_PLATFORM_FILE_RD_ONLY);
    int32_t bytes = thuwb_platform_filesystem.fread(file, (uint8_t *)stored, sizeof(stored));
    int32_t close_result = thuwb_platform_filesystem.fclose(file);
    if (close_result == 0 && bytes == DEVICE_SN_LENGTH && valid_device_sn(stored, (size_t)bytes)) {
        memcpy(uwb_config.SN, stored, sizeof(stored));
    } else {
        snprintf(uwb_config.SN, sizeof(uwb_config.SN), "5401190000%02u", (unsigned)active_device_id);
    }
}

void cmd_load_boot_settings(uint8_t fallback_device_id)
{
    /* Existing records contain ID and then the timing/output settings.
     * New records append SLOT_US as a little-endian uint16. */
    uint8_t settings[5] = {0, 0, THUMAC_UART_MATRIX, 0, 0};
    thuwb_platform_file_t file = thuwb_platform_filesystem.fopen(
        boot_settings_path, THUWB_PLATFORM_FILE_RD_ONLY);
    int32_t bytes = thuwb_platform_filesystem.fread(file, settings, sizeof(settings));
    int32_t close_result = thuwb_platform_filesystem.fclose(file);

    active_device_id = uwb_config.id >= 1 && uwb_config.id <= (int)TDMA_MAC_NODES
        ? (uint8_t)uwb_config.id : fallback_device_id;
    active_slot_us = TDMA_CONFIG_MIN_SLOT_US;
    thumac_task_timing_enabled = DEFAULT_TASK_TIMING;
    thumac_uart_outputs = THUMAC_UART_MATRIX | THUMAC_BOOT_DIAG;
    if (close_result == 0 && (bytes == 2 || bytes == 3 || bytes == (int32_t)sizeof(settings)) &&
        settings[0] >= 1 && settings[0] <= TDMA_MAC_NODES) {
        active_device_id = settings[0];
        if (bytes >= 3 && settings[1] <= 1 &&
            (settings[2] & ~(THUMAC_UART_SAVED_FLAGS | THUMAC_UART_DIAG |
                             THUMAC_UART_LEGACY_CSV)) == 0) {
            thumac_task_timing_enabled = settings[1];
            thumac_uart_outputs = (settings[2] & THUMAC_UART_SAVED_FLAGS) | THUMAC_BOOT_DIAG;
        }
        if (bytes == (int32_t)sizeof(settings)) {
            const uint16_t slot_us = (uint16_t)settings[3] | (uint16_t)((uint16_t)settings[4] << 8);
            if (valid_slot_us(slot_us)) active_slot_us = slot_us;
        }
    }
    uwb_config.id = active_device_id;
    load_device_sn();
}

static uint8_t save_verified_settings(const char *path, uint8_t *settings, uint32_t size)
{
    uint8_t readback[DEVICE_SN_LENGTH];
    if (size > sizeof(readback)) return B_CMD_RET_FAIL;

    thuwb_platform_file_t file = thuwb_platform_filesystem.fopen(
        path, THUWB_PLATFORM_FILE_WR_ONLY | THUWB_PLATFORM_FILE_CREATE);
    int32_t bytes = thuwb_platform_filesystem.fwrite(file, settings, size);
    int32_t close_result = thuwb_platform_filesystem.fclose(file);
    if (close_result != 0 || bytes != (int32_t)size) return B_CMD_RET_FAIL;

    /* The flash backend does not expose hardware status to LittleFS. */
    file = thuwb_platform_filesystem.fopen(path, THUWB_PLATFORM_FILE_RD_ONLY);
    bytes = thuwb_platform_filesystem.fread(file, readback, size);
    close_result = thuwb_platform_filesystem.fclose(file);
    if (close_result != 0 || bytes != (int32_t)size ||
        memcmp(settings, readback, size) != 0) return B_CMD_RET_FAIL;
    return B_CMD_RET_PASS;
}

static uint8_t save_boot_settings(uint8_t device_id, uint8_t timing_enabled,
                                  uint8_t outputs, uint16_t slot_us)
{
    uint8_t settings[5] = {device_id, timing_enabled, outputs & THUMAC_UART_SAVED_FLAGS,
                           (uint8_t)slot_us, (uint8_t)(slot_us >> 8)};
    return save_verified_settings(boot_settings_path, settings, sizeof(settings));
}

uint8_t cmd_config_reset_requested(void)
{
    return config_reset_requested;
}

uint8_t isFloat(const char *str, float *result) {
    char *endptr;
    float floatValue = strtof(str, &endptr);
    
    if (*endptr != '\0' || endptr == str) {
        return 1; // ת��ʧ�ܻ��޷�ת������
    }
    
    *result = floatValue;
    return 0;
}

// To pre-set pose of a node.
uint8_t cmd_pose( uint8_t argc, char* argv[] )
{
    if( argc == 1 )
    {
        char buf[ 256 ];
        read_uwb_config();
        sprintf( buf, "static flag = %d, pos = %f, %f, %f, att = %f, %f, %f\r\n", uwb_config.pose_static,
                                    uwb_config.pos[ 0 ], uwb_config.pos[ 1 ], uwb_config.pos[ 2 ],
                                    uwb_config.att[ 0 ], uwb_config.att[ 1 ], uwb_config.att[ 2 ] );
        b_cmd_put_str( buf );

        return B_CMD_RET_PASS;
    }
    else if( argc == 2 )
    {
        if( strcmp( argv[ 1 ], "STATIC" ) == 0 )
        {
            uwb_config.pose_static = 1;
            wirte_uwb_config();
        }
        else
        {
            uwb_config.pose_static = 0;
            wirte_uwb_config();
        }

        return B_CMD_RET_PASS;
    }
    else if( argc == 7 )
    {
        float tmp;

        isFloat( argv[ 1 ], &tmp );
        uwb_config.pos[ 0 ] = tmp;
        isFloat( argv[ 2 ], &tmp );
        uwb_config.pos[ 1 ] = tmp;
        isFloat( argv[ 3 ], &tmp );
        uwb_config.pos[ 2 ] = tmp;
        isFloat( argv[ 4 ], &tmp );
        uwb_config.att[ 0 ] = tmp;
        isFloat( argv[ 5 ], &tmp );
        uwb_config.att[ 1 ] = tmp;
        isFloat( argv[ 6 ], &tmp );
        uwb_config.att[ 2 ] = tmp;

        wirte_uwb_config();

        return B_CMD_RET_PASS;
    }
}

// This flag and cmd control whether bytes recv from uart should be passed to cmd parser - WM, 20230912.
extern uwb_config_t  uwb_config;
uint8_t cmd_pdoa(uint8_t argc, char* argv[])
{
	char buf[256];
    if (argc == 1) {
        read_uwb_config();
        sprintf(buf,"PDOA1 = %d  PDOA2 = %d  PDOA3 = %d\r\n",uwb_config.pdoa1,uwb_config.pdoa2,uwb_config.pdoa3);
        b_cmd_put_str(buf);
        
    } else if (argc == 2) {
		if(!strcmp(argv[1],"GET"))
		{
			read_uwb_config();
			sprintf(buf,"PDOA1 = %d  PDOA2 = %d  PDOA3 = %d\r\n",uwb_config.pdoa1,uwb_config.pdoa2,uwb_config.pdoa3);
			b_cmd_put_str(buf);
			
		}else return B_CMD_RET_FAIL;
        
	} else if(argc == 4) {
		float par1=0,par2=0,par3=0;
		uint8_t ret = 0;
		ret += isFloat(argv[1],&par1);
		ret += isFloat(argv[2],&par2);
		ret += isFloat(argv[3],&par3);
		if(!ret){
			read_uwb_config();
			uwb_config.pdoa1 = (short)par1;
			uwb_config.pdoa2 = (short)par2;
			uwb_config.pdoa3 = (short)par3;
			wirte_uwb_config();
		}else return B_CMD_RET_FAIL;
	}else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}

uint8_t cmd_sn(uint8_t argc, char* argv[])
{
    char buf[32];
    if (argc == 2 && strcmp(argv[1], "GET") != 0) {
        if (!valid_device_sn(argv[1], strlen(argv[1]))) return B_CMD_RET_FAIL;
        if (save_verified_settings(device_sn_path, (uint8_t *)argv[1], DEVICE_SN_LENGTH) != B_CMD_RET_PASS)
            return B_CMD_RET_FAIL;
        memcpy(uwb_config.SN, argv[1], DEVICE_SN_LENGTH + 1);
        return B_CMD_RET_PASS;
    }
    if (argc != 1 && argc != 2) return B_CMD_RET_FAIL;
    snprintf(buf, sizeof(buf), "SN = %s\r\n", uwb_config.SN);
    b_cmd_put_str(buf);
    return B_CMD_RET_PASS;
}

/* Queue a whole reply so binary frames cannot split its text in the UART queue. */
static uint8_t send_command_response(char *buf, size_t len)
{
    if (thuwb_platform_host_port.put == NULL) return B_CMD_RET_FAIL;
    thuwb_platform_host_port.put((uint32_t)len, (uint8_t *)buf);
    return B_CMD_RET_PASS;
}

#define RX_TEST_MAX_FRAME 2048U
#define RX_TEST_TYPE 0x3DU
#define RX_TEST_MIN_BODY 8U  /* uint32 sequence, type, status, low sequence byte, checksum */

static struct {
    uint32_t bytes, frames, crc_errors, length_errors, partial_frames, sequence_errors, tail_errors;
    uint32_t dropped_start, next_sequence, sequence;
    uint16_t position, length;
    uint8_t checksum, enabled, tail_valid;
    TickType_t last_batch;
} rx_test;

static uint32_t rx_dropped_bytes(void)
{
    if (thuwb_platform_host_port.rx_dropped_bytes == NULL) return 0;
    return thuwb_platform_host_port.rx_dropped_bytes();
}

static uint8_t cmd_rxtest(uint8_t argc, char *argv[])
{
    if (argc != 2U) return B_CMD_RET_FAIL;
    if (strcmp(argv[1], "ON") == 0) {
        memset(&rx_test, 0, sizeof(rx_test));
        rx_test.dropped_start = rx_dropped_bytes();
        rx_test.enabled = 1;
    } else if (strcmp(argv[1], "OFF") == 0) {
        rx_test.enabled = 0;
    } else {
        return B_CMD_RET_FAIL;
    }
    return B_CMD_RET_PASS;
}

static uint8_t cmd_rxtest_query(uint8_t argc, char *argv[])
{
    char buf[192];
    (void)argc;
    (void)argv;
    const int len = snprintf(buf, sizeof(buf),
        "+RXTEST:ON=%u,BYTES=%lu,FRAMES=%lu,CRC=%lu,LENGTH=%lu,PARTIAL=%lu,SEQ=%lu,TAIL=%lu,DROPPED=%lu\r\n",
        (unsigned)rx_test.enabled, (unsigned long)rx_test.bytes, (unsigned long)rx_test.frames,
        (unsigned long)rx_test.crc_errors, (unsigned long)rx_test.length_errors,
        (unsigned long)rx_test.partial_frames, (unsigned long)rx_test.sequence_errors,
        (unsigned long)rx_test.tail_errors,
        (unsigned long)(rx_dropped_bytes() - rx_test.dropped_start));
    if (len < 0 || (size_t)len >= sizeof(buf)) return B_CMD_RET_FAIL;
    return send_command_response(buf, (size_t)len);
}

/* Opt-in sink for the benchmark. It validates framing without logging per frame. */
static uint8_t receive_test_byte(uint8_t ch)
{
    if (rx_test.position == 0U && ch != 0xEBU) return 0;
    ++rx_test.bytes;
    switch (rx_test.position) {
    case 0: break;
    case 1:
        if (ch != 0x90U) {
            rx_test.position = ch == 0xEBU ? 1U : 0U;
            return 1;
        }
        break;
    case 2:
        rx_test.length = ch;
        rx_test.checksum = ch;
        rx_test.sequence = 0;
        rx_test.tail_valid = 1;
        break;
    case 3:
        rx_test.length |= (uint16_t)ch << 8;
        if (rx_test.length < RX_TEST_MIN_BODY || rx_test.length > RX_TEST_MAX_FRAME - 4U) {
            ++rx_test.length_errors;
            rx_test.position = 0;
            return 1;
        }
        rx_test.checksum += ch;
        break;
    default:
        if (rx_test.position == rx_test.length + 3U) {
            if (ch != rx_test.checksum) {
                ++rx_test.crc_errors;
            } else if (!rx_test.tail_valid) {
                ++rx_test.tail_errors;
            } else {
                ++rx_test.frames;
                if (rx_test.sequence != rx_test.next_sequence) ++rx_test.sequence_errors;
                rx_test.next_sequence = rx_test.sequence + 1U;
            }
            rx_test.position = 0;
            return 1;
        }
        if (rx_test.position < 8U) {
            rx_test.sequence |= (uint32_t)ch << (8U * (rx_test.position - 4U));
        }
        if ((rx_test.position == rx_test.length && ch != RX_TEST_TYPE) ||
            (rx_test.position == rx_test.length + 1U && ch != 1U) ||
            (rx_test.position == rx_test.length + 2U && ch != (uint8_t)rx_test.sequence)) {
            rx_test.tail_valid = 0;
        }
        rx_test.checksum += ch;
        break;
    }
    ++rx_test.position;
    return 1;
}

static uint8_t cmd_list(uint8_t argc, char *argv[])
{
    extern b_cmd_t cmds[];
    const b_cmd_t *cmd;
    char buf[512] = "CMD LIST:\r\n";
    size_t used = sizeof("CMD LIST:\r\n") - 1U;
    (void)argv;
    if (argc != 1) return B_CMD_RET_FAIL;
    for (cmd = cmds; cmd->name != NULL; ++cmd) {
        int len = snprintf(buf + used, sizeof(buf) - used, B_CMD_HEAD_STR "%s\r\n", cmd->name);
        if (len < 0 || (size_t)len >= sizeof(buf) - used) return B_CMD_RET_FAIL;
        used += (size_t)len;
    }
    return send_command_response(buf, used);
}

static uint8_t cmd_status(uint8_t argc, char *argv[])
{
    char buf[256];
    int len;
    const uint8_t outputs = thumac_uart_outputs;
    (void)argv;
    if (argc != 1) return B_CMD_RET_FAIL;
    len = snprintf(buf, sizeof(buf),
        "DEVICEID = %u\r\nSN = %.13s\r\n"
        "MATRIXOUT = %s\r\nIMUOUT = %s\r\nUWBOUT = %s\r\n"
        "TASKTIMING = %s\r\nDIAGOUT = %s\r\nUWBFORMAT = LEGACY\r\n"
        "RANGECOEF = %d\r\n",
        (unsigned)active_device_id, uwb_config.SN,
        (outputs & THUMAC_UART_MATRIX) ? "ON" : "OFF",
        (outputs & THUMAC_UART_IMU) ? "ON" : "OFF",
        (outputs & THUMAC_UART_UWB) ? "ON" : "OFF",
        thumac_task_timing_enabled ? "ON" : "OFF",
        (outputs & THUMAC_UART_DIAG) ? "ON" : "OFF",
        uwb_config.rangeCoef);
    if (len < 0 || (size_t)len >= sizeof(buf)) return B_CMD_RET_FAIL;
    return send_command_response(buf, (size_t)len);
}

static uint8_t cmd_maccfg_query(uint8_t argc, char *argv[])
{
    char buf[192];
    (void)argc;
    (void)argv;
    const int len = snprintf(buf, sizeof(buf),
        "+MACCFG:ROLE=ANCHOR,SLOT_US=%u,SLOTS_PER_SF=%u,SF_PER_FR=1,"
        "FR_PER_GRP=1,GRP_CNT=1,LOCAL_GRP=1,LOCAL_ID=%u,LOG=NA\r\n",
        (unsigned)active_slot_us, TDMA_MAC_NODES, (unsigned)active_device_id);
    if (len < 0 || (size_t)len >= sizeof(buf)) return B_CMD_RET_FAIL;
    return send_command_response(buf, (size_t)len);
}

static uint8_t cmd_maccfg_set(uint8_t argc, char *argv[])
{
    enum { SLOT_FIELD = 1, ID_FIELD = 2 };
    uint8_t seen = 0;
    uint8_t device_id = active_device_id;
    uint16_t slot_us = active_slot_us;
    const char *field;
    char *end;

    if (argc != 2) return B_CMD_RET_FAIL;
    field = argv[1];
    for (;;) {
        uint8_t key;
        unsigned long value;
        if (strncmp(field, "SLOT_US=", 8) == 0) {
            key = SLOT_FIELD;
            field += 8;
        } else if (strncmp(field, "LOCAL_ID=", 9) == 0) {
            key = ID_FIELD;
            field += 9;
        } else {
            return B_CMD_RET_FAIL;
        }
        if ((seen & key) || *field < '0' || *field > '9') return B_CMD_RET_FAIL;
        value = strtoul(field, &end, 10);
        if (*end != '\0' && *end != ',') return B_CMD_RET_FAIL;
        if (key == SLOT_FIELD) {
            if (value > TDMA_CONFIG_MAX_SLOT_US || !valid_slot_us((uint32_t)value))
                return B_CMD_RET_FAIL;
            slot_us = (uint16_t)value;
        } else {
            if (value < 1 || value > TDMA_MAC_NODES) return B_CMD_RET_FAIL;
            device_id = (uint8_t)value;
        }
        seen |= key;
        if (*end == '\0') break;
        field = end + 1;
    }
    if (device_id == active_device_id && slot_us == active_slot_us) return B_CMD_RET_PASS;
    if (save_boot_settings(device_id, thumac_task_timing_enabled, thumac_uart_outputs, slot_us)
        != B_CMD_RET_PASS) return B_CMD_RET_FAIL;
    config_reset_requested = 1;
    return B_CMD_RET_PASS;
}

static uint8_t cmd_phycfg_query(uint8_t argc, char *argv[])
{
    extern thuwb_chip_config_t thuwb_chip_config;
    const thuwb_chip_config_t *cfg = &thuwb_chip_config;
    char buf[192];
    (void)argc;
    (void)argv;
    /* These are the DW3000 driver's effective rate and preamble mappings. */
    const char *rate = cfg->bit_rate == THUWB_CHIP_BITRATE_6M8 ? "6M8" : "850K";
    unsigned preamble = 128U;
    if (cfg->preamble_len == THUWB_CHIP_PREAMBLE_LEN_256) preamble = 256U;
    if (cfg->preamble_len == THUWB_CHIP_PREAMBLE_LEN_512) preamble = 512U;
    const int len = snprintf(buf, sizeof(buf),
        "+PHYCFG:TXPWR=NA,FREQ=NA,RATE=%s,BIAS=NA,PREAMBLE_LEN=%u,AOA=NA,"
        "LOG=NA,CHANNEL=%u,ANT_SWITCH=%u\r\n",
        rate, preamble, cfg->channel_sel == THUWB_CHIP_CHANNEL_SEL_9 ? 9U : 5U,
        (unsigned)(cfg->ant_switch == THUWB_CHIP_ANT_SWITCH_ON));
    if (len < 0 || (size_t)len >= sizeof(buf)) return B_CMD_RET_FAIL;
    return send_command_response(buf, (size_t)len);
}

static uint8_t cmd_algocfg_query(uint8_t argc, char *argv[])
{
    char buf[192];
    const uint8_t outputs = thumac_uart_outputs;
    (void)argc;
    (void)argv;
    const int len = snprintf(buf, sizeof(buf),
        "+ALGOCFG:SYNC=1,RANGING=NA,TDOA=0,TDMA=1,LOG=NA,RESULT_LOG=NA,ROS=0,"
        "UWBOUT=%u,MATRIXOUT=%u,IMUOUT=%u,DIAGOUT=%u,TASKTIMING=%u\r\n",
        (unsigned)((outputs & THUMAC_UART_UWB) != 0),
        (unsigned)((outputs & THUMAC_UART_MATRIX) != 0),
        (unsigned)((outputs & THUMAC_UART_IMU) != 0),
        (unsigned)((outputs & THUMAC_UART_DIAG) != 0),
        (unsigned)thumac_task_timing_enabled);
    if (len < 0 || (size_t)len >= sizeof(buf)) return B_CMD_RET_FAIL;
    return send_command_response(buf, (size_t)len);
}

uint8_t cmd_deviceid(uint8_t argc, char* argv[])
{
    char *end;
    long id;
    if (argc == 1) {
        char buf[32];
        snprintf(buf, sizeof(buf), "DEVICEID = %u\r\n", (unsigned)active_device_id);
        b_cmd_put_str(buf);
        return B_CMD_RET_PASS;
    }
    if (argc != 2) return B_CMD_RET_FAIL;
    id = strtol(argv[1], &end, 10);
    if (end == argv[1] || *end != '\0' || id < 1 || id > (long)TDMA_MAC_NODES)
        return B_CMD_RET_FAIL;
    if (save_boot_settings((uint8_t)id, thumac_task_timing_enabled,
                           thumac_uart_outputs, active_slot_us) != B_CMD_RET_PASS)
        return B_CMD_RET_FAIL;
    config_reset_requested = 1;
    return B_CMD_RET_PASS;
}

static uint8_t cmd_tasktiming(uint8_t argc, char* argv[])
{
    if (argc == 1) {
        b_cmd_put_str(thumac_task_timing_enabled ? "TASKTIMING = ON\r\n" : "TASKTIMING = OFF\r\n");
        return B_CMD_RET_PASS;
    }
    if (argc != 2) return B_CMD_RET_FAIL;
    uint8_t enabled;
    if (!strcmp(argv[1], "ON")) enabled = 1U;
    else if (!strcmp(argv[1], "OFF")) enabled = 0U;
    else return B_CMD_RET_FAIL;
    if (enabled == thumac_task_timing_enabled) return B_CMD_RET_PASS;
    if (save_boot_settings(active_device_id, enabled, thumac_uart_outputs, active_slot_us) != B_CMD_RET_PASS)
        return B_CMD_RET_FAIL;
    config_reset_requested = 1;
    return B_CMD_RET_PASS;
}

uint8_t cmd_sofeware(uint8_t argc, char* argv[])
{
//    char buf[256];
//    sprintf(buf, "SOFTWARE VERSION a-t-nRF52840-000.01.02-dev-bi303\r\n");
    b_cmd_put_str(software);
    return B_CMD_RET_PASS;
}

uint8_t cmd_rangecoef(uint8_t argc, char* argv[])
{
    char buf[256];
    if (argc == 1) {
		read_uwb_config();
        sprintf(buf,"RANGECOEF = %d\r\n",uwb_config.rangeCoef);
        b_cmd_put_str(buf);
			
	} else if (argc == 2) {
        float par=0;
		uint8_t ret = 0;
		ret += isFloat(argv[1],&par);

		if(!ret){
			read_uwb_config();
			uwb_config.rangeCoef = (short)par;
			wirte_uwb_config();
		}else return B_CMD_RET_FAIL;
	} else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}
    
uint8_t cmd_aoacoef(uint8_t argc, char* argv[])
{
    char buf[320];
    if (argc == 1) {
		read_uwb_config();
        sprintf(buf,"AOACOEF = %d %d %d %d %d %d %d %d %d %d %d %d\r\n%d %d %d %d %d %d %d %d %d %d %d %d\r\n%d %d %d %d %d %d %d %d %d %d %d %d\r\n",
                                                                    uwb_config.aoaCoef[0],uwb_config.aoaCoef[1],
                                                                    uwb_config.aoaCoef[2],uwb_config.aoaCoef[3],
                                                                    uwb_config.aoaCoef[4],uwb_config.aoaCoef[5],
                                                                    uwb_config.aoaCoef[6],uwb_config.aoaCoef[7],
                                                                    uwb_config.aoaCoef[8],uwb_config.aoaCoef[9],
                                                                    uwb_config.aoaCoef[10],uwb_config.aoaCoef[11],
                                                                    uwb_config.aoaCoef[12],uwb_config.aoaCoef[13],
                                                                    uwb_config.aoaCoef[14],uwb_config.aoaCoef[15],
                                                                    uwb_config.aoaCoef[16],uwb_config.aoaCoef[17],
                                                                    uwb_config.aoaCoef[18],uwb_config.aoaCoef[19],
                                                                    uwb_config.aoaCoef[20],uwb_config.aoaCoef[21],
                                                                    uwb_config.aoaCoef[22],uwb_config.aoaCoef[23],
                                                                    uwb_config.aoaCoef[24],uwb_config.aoaCoef[25],
                                                                    uwb_config.aoaCoef[26],uwb_config.aoaCoef[27],
                                                                    uwb_config.aoaCoef[28],uwb_config.aoaCoef[29],
                                                                    uwb_config.aoaCoef[30],uwb_config.aoaCoef[31],
                                                                    uwb_config.aoaCoef[32],uwb_config.aoaCoef[33],
                                                                    uwb_config.aoaCoef[34],uwb_config.aoaCoef[35]);
        b_cmd_put_str(buf);
			
	} else if (argc == 37) {
	        float par[36]={0};
		uint8_t ret = 0;
		ret += isFloat(argv[1],&par[0]);ret += isFloat(argv[2],&par[1]);ret += isFloat(argv[3],&par[2]);
        ret += isFloat(argv[4],&par[3]);ret += isFloat(argv[5],&par[4]);ret += isFloat(argv[6],&par[5]);
        ret += isFloat(argv[7],&par[6]);ret += isFloat(argv[8],&par[7]);ret += isFloat(argv[9],&par[8]);
        ret += isFloat(argv[10],&par[9]);ret += isFloat(argv[11],&par[10]);ret += isFloat(argv[12],&par[11]);
        ret += isFloat(argv[13],&par[12]);ret += isFloat(argv[14],&par[13]);ret += isFloat(argv[15],&par[14]);
        ret += isFloat(argv[16],&par[15]);ret += isFloat(argv[17],&par[16]);ret += isFloat(argv[18],&par[17]);
        ret += isFloat(argv[19],&par[18]);ret += isFloat(argv[20],&par[19]);ret += isFloat(argv[21],&par[20]);
        ret += isFloat(argv[22],&par[21]);ret += isFloat(argv[23],&par[22]);ret += isFloat(argv[24],&par[23]);
        ret += isFloat(argv[25],&par[24]);ret += isFloat(argv[26],&par[25]);ret += isFloat(argv[27],&par[26]);
        ret += isFloat(argv[28],&par[27]);ret += isFloat(argv[29],&par[28]);ret += isFloat(argv[30],&par[29]);
        ret += isFloat(argv[31],&par[30]);ret += isFloat(argv[32],&par[31]);ret += isFloat(argv[33],&par[32]);
        ret += isFloat(argv[34],&par[33]);ret += isFloat(argv[35],&par[34]);ret += isFloat(argv[36],&par[35]);

		if(!ret){
			read_uwb_config();
			uwb_config.aoaCoef[0] = par[0];uwb_config.aoaCoef[1] = par[1];uwb_config.aoaCoef[2] = par[2];
            uwb_config.aoaCoef[3] = par[3];uwb_config.aoaCoef[4] = par[4];uwb_config.aoaCoef[5] = par[5];
            uwb_config.aoaCoef[6] = par[6];uwb_config.aoaCoef[7] = par[7];uwb_config.aoaCoef[8] = par[8];
            uwb_config.aoaCoef[9] = par[9];uwb_config.aoaCoef[10] = par[10]; uwb_config.aoaCoef[11] = par[11];
            uwb_config.aoaCoef[12] = par[12];uwb_config.aoaCoef[13] = par[13]; uwb_config.aoaCoef[14] = par[14];
            uwb_config.aoaCoef[15] = par[15];uwb_config.aoaCoef[16] = par[16]; uwb_config.aoaCoef[17] = par[17];
            uwb_config.aoaCoef[18] = par[18];uwb_config.aoaCoef[19] = par[19]; uwb_config.aoaCoef[20] = par[20];
            uwb_config.aoaCoef[21] = par[21];uwb_config.aoaCoef[22] = par[22]; uwb_config.aoaCoef[23] = par[23];
            uwb_config.aoaCoef[24] = par[24];uwb_config.aoaCoef[25] = par[25]; uwb_config.aoaCoef[26] = par[26];
            uwb_config.aoaCoef[27] = par[27];uwb_config.aoaCoef[28] = par[28]; uwb_config.aoaCoef[29] = par[29];
            uwb_config.aoaCoef[30] = par[30];uwb_config.aoaCoef[31] = par[31]; uwb_config.aoaCoef[32] = par[32];
            uwb_config.aoaCoef[33] = par[33];uwb_config.aoaCoef[34] = par[34]; uwb_config.aoaCoef[35] = par[35];
            uwb_config.aoaCoef[36] = 360 + par[0];
            
            uwb_config.aoaCoefK[0] = 10.0f / (par[1] - par[0]);
            uwb_config.aoaCoefK[1] = 10.0f / (par[2] - par[1]);
            uwb_config.aoaCoefK[2] = 10.0f / (par[3] - par[2]);
            uwb_config.aoaCoefK[3] = 10.0f / (par[4] - par[3]);
            uwb_config.aoaCoefK[4] = 10.0f / (par[5] - par[4]);
            uwb_config.aoaCoefK[5] = 10.0f / (par[6] - par[5]);
            uwb_config.aoaCoefK[6] = 10.0f / (par[7] - par[6]);
            uwb_config.aoaCoefK[7] = 10.0f / (par[8] - par[7]);
            uwb_config.aoaCoefK[8] = 10.0f / (par[9] - par[8]);
            uwb_config.aoaCoefK[9] = 10.0f / (par[10] - par[9]);
            uwb_config.aoaCoefK[10] = 10.0f / (par[11] - par[10]);
            uwb_config.aoaCoefK[11] = 10.0f / (par[12] - par[11]);
            uwb_config.aoaCoefK[12] = 10.0f / (par[13] - par[12]);
            uwb_config.aoaCoefK[13] = 10.0f / (par[14] - par[13]);
            uwb_config.aoaCoefK[14] = 10.0f / (par[15] - par[14]);
            uwb_config.aoaCoefK[15] = 10.0f / (par[16] - par[15]);
            uwb_config.aoaCoefK[16] = 10.0f / (par[17] - par[16]);
            uwb_config.aoaCoefK[17] = 10.0f / (par[18] - par[17]);
            uwb_config.aoaCoefK[18] = 10.0f / (par[19] - par[18]);
            uwb_config.aoaCoefK[19] = 10.0f / (par[20] - par[19]);
            uwb_config.aoaCoefK[20] = 10.0f / (par[21] - par[20]);
            uwb_config.aoaCoefK[21] = 10.0f / (par[22] - par[21]);
            uwb_config.aoaCoefK[22] = 10.0f / (par[23] - par[22]);
            uwb_config.aoaCoefK[23] = 10.0f / (par[24] - par[23]);
            uwb_config.aoaCoefK[24] = 10.0f / (par[25] - par[24]);
            uwb_config.aoaCoefK[25] = 10.0f / (par[26] - par[25]);
            uwb_config.aoaCoefK[26] = 10.0f / (par[27] - par[26]);
            uwb_config.aoaCoefK[27] = 10.0f / (par[28] - par[27]);
            uwb_config.aoaCoefK[28] = 10.0f / (par[29] - par[28]);
            uwb_config.aoaCoefK[29] = 10.0f / (par[30] - par[29]);
            uwb_config.aoaCoefK[30] = 10.0f / (par[31] - par[30]);
            uwb_config.aoaCoefK[31] = 10.0f / (par[32] - par[31]);
            uwb_config.aoaCoefK[32] = 10.0f / (par[33] - par[32]);
            uwb_config.aoaCoefK[33] = 10.0f / (par[34] - par[33]);
            uwb_config.aoaCoefK[34] = 10.0f / (par[35] - par[34]);
            uwb_config.aoaCoefK[35] = 10.0f / (360 + par[0] - par[35]);           
            
			wirte_uwb_config();
		}else return B_CMD_RET_FAIL;
	} else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}

uint8_t cmd_aoaoffset(uint8_t argc, char* argv[])
{
    char buf[256];
    if (argc == 1) {
		read_uwb_config();
        sprintf(buf,"AOAOFFSET = %d\r\n",uwb_config.aoaOffset);
        b_cmd_put_str(buf);
			
	} else if (argc == 2) {
        float par=0;
		uint8_t ret = 0;
		ret += isFloat(argv[1],&par);

		if(!ret){
			read_uwb_config();
			uwb_config.aoaOffset = (short)par;
			wirte_uwb_config();
		}else return B_CMD_RET_FAIL;
	} else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}
    
static uint8_t set_uart_outputs(uint8_t outputs)
{
    /* The temporary diagnostic stream must work even when flash is unavailable. */
    if (((outputs ^ thumac_uart_outputs) & THUMAC_UART_SAVED_FLAGS) != 0 &&
        save_boot_settings(active_device_id, thumac_task_timing_enabled,
                           outputs, active_slot_us) != B_CMD_RET_PASS)
        return B_CMD_RET_FAIL;
    thumac_uart_outputs = outputs;
    return B_CMD_RET_PASS;
}

static uint8_t cmd_uart_output(uint8_t argc, char *argv[], uint8_t flag)
{
    uint8_t outputs = thumac_uart_outputs;
    if (argc == 1) {
        char buf[32];
        snprintf(buf, sizeof(buf), "%s = %s\r\n", argv[0], (outputs & flag) ? "ON" : "OFF");
        b_cmd_put_str(buf);
        return B_CMD_RET_PASS;
    }
    if (argc != 2) return B_CMD_RET_FAIL;
    if (!strcmp(argv[1], "ON")) return set_uart_outputs(outputs | flag);
    if (!strcmp(argv[1], "OFF")) return set_uart_outputs(outputs & ~flag);
    return B_CMD_RET_FAIL;
}

static uint8_t cmd_matrixout(uint8_t argc, char *argv[])
{
    return cmd_uart_output(argc, argv, THUMAC_UART_MATRIX);
}

static uint8_t cmd_imuout(uint8_t argc, char *argv[])
{
    return cmd_uart_output(argc, argv, THUMAC_UART_IMU);
}

static uint8_t cmd_uwbout(uint8_t argc, char *argv[])
{
    return cmd_uart_output(argc, argv, THUMAC_UART_UWB);
}

static uint8_t cmd_diagout(uint8_t argc, char *argv[])
{
    return cmd_uart_output(argc, argv, THUMAC_UART_DIAG);
}

uint8_t cmd_ota(uint8_t argc, char* argv[])
{
    (void)argc;
    (void)argv;
    ota_requested = 1U;
    return B_CMD_RET_PASS;
}

uint8_t cmd_ota_requested(void)
{
    return ota_requested;
}

b_cmd_t cmds[]=
{
	{
			.name = "LIST",
			.cb = (b_cmd_cb_t *)cmd_list
	},
	{
			.name = "PDOA",
			.cb = (b_cmd_cb_t *)cmd_pdoa
	},
	{
			.name = "SN",
			.cb = (b_cmd_cb_t *)cmd_sn
	},
        {
            .name = "MACCFG",
            .cb = cmd_maccfg_set
        },
        {
            .name = "MACCFG?",
            .cb = (b_cmd_cb_t *)cmd_maccfg_query
        },
        {
            .name = "PHYCFG?",
            .cb = (b_cmd_cb_t *)cmd_phycfg_query
        },
        {
            .name = "ALGOCFG?",
            .cb = (b_cmd_cb_t *)cmd_algocfg_query
        },
    {
            .name = "RXTEST",
            .cb = cmd_rxtest
    },
    {
            .name = "RXTEST?",
            .cb = cmd_rxtest_query
    },
    {
            .name = "STATUS",
            .cb = (b_cmd_cb_t *)cmd_status
    },
    {
            .name = "DEVICEID",
            .cb = (b_cmd_cb_t *)cmd_deviceid
    },
    {
            .name = "TASKTIMING",
            .cb = (b_cmd_cb_t *)cmd_tasktiming
    },
    {
            .name = "SW",
            .cb = (b_cmd_cb_t *)cmd_sofeware
    },
    {
            .name = "OTA",
            .cb = (b_cmd_cb_t *)cmd_ota
    },
    {
            .name = "RANGECOEF",
            .cb = (b_cmd_cb_t *)cmd_rangecoef
    },
    {
            .name = "AOACOEF",
            .cb = (b_cmd_cb_t *)cmd_aoacoef
    },
    {
            .name = "AOAOFFSET",
            .cb = (b_cmd_cb_t *)cmd_aoaoffset
    },
    {
            .name = "MATRIXOUT",
            .cb = (b_cmd_cb_t *)cmd_matrixout
    },
    {
            .name = "IMUOUT",
            .cb = (b_cmd_cb_t *)cmd_imuout
    },
    {
            .name = "UWBOUT",
            .cb = (b_cmd_cb_t *)cmd_uwbout
    },
    {
            .name = "DIAGOUT",
            .cb = (b_cmd_cb_t *)cmd_diagout
    },
    {
            .name = "POSE",
            .cb = (b_cmd_cb_t *)cmd_pose
    },
	{
			.name = NULL,
			.cb = NULL
	},
};

static void send_to_host(const char *data, size_t len)
{
    if (thuwb_platform_host_port.put != NULL) {
        thuwb_platform_host_port.put((uint32_t)len, (uint8_t *)data);
    }
}

void cmds_init(void)
{
    ring_buf_init(&uart_ring_buf, cmds_buff, sizeof(cmds_buff));
    b_cmd_init(cmds, send_to_host);
}

void cmds_task(void)
{
    if (rx_test.enabled) {
        const TickType_t now = xTaskGetTickCount();
        if (rx_test.position != 0U && now - rx_test.last_batch >= pdMS_TO_TICKS(100)) {
            ++rx_test.partial_frames;
            rx_test.position = 0;
        }
        if (ring_buf_len(&uart_ring_buf) != 0U) rx_test.last_batch = now;
    }
    while (ring_buf_len(&uart_ring_buf) != 0U) {
        uint8_t ch;
        ring_buf_get(&uart_ring_buf, &ch, 1);
        if (!rx_test.enabled || !receive_test_byte(ch)) b_cmd_parse_char(ch);
        if (ota_requested || config_reset_requested) break;
    }
}
