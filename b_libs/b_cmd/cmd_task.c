#include "cmd_task.h"
#include "uart.h"
#include "common.h"
// #include "port_fs.h"
#include "user_ble_api.h"
#include "thuwb_platform.h"
#include "app_util_platform.h"
#include "FreeRTOS.h"
#include "task.h"


// Main consumes this ring; UART/TIMER interrupts only append complete DMA spans.
uint8_t cmds_buff[4096];
ring_buf_t uart_ring_buf;
static volatile uint8_t ota_requested;
uint8_t software[60] = "SOFTWARE VERSION a-t-nRF52840-000.01.04-dev-bi303\r\n";

extern thuwb_platform_filesystem_t thuwb_platform_filesystem;
extern thuwb_platform_host_port_t thuwb_platform_host_port;

uwb_config_t uwb_config;

void read_uwb_config_wo_file(void)
{
    memcpy((unsigned char *)&uwb_config, (unsigned char *)0xf1000, sizeof(uwb_config_t));
}

void write_uwb_config(void)
{
    user_write_flash((unsigned char *)0xf1000, (unsigned char *)&uwb_config, sizeof(uwb_config_t));
}

void read_uwb_config(void)
{
	thuwb_platform_file_t fp = thuwb_platform_filesystem.fopen( "uwb_config.txt", THUWB_PLATFORM_FILE_RDWR | THUWB_PLATFORM_FILE_CREATE );
	thuwb_platform_filesystem.fread( fp, ( uint8* )&uwb_config, sizeof(uwb_config) );
    thuwb_platform_filesystem.fclose( fp );
}

void wirte_uwb_config(void)
{
    thuwb_platform_file_t fp = thuwb_platform_filesystem.fopen( "uwb_config.txt", THUWB_PLATFORM_FILE_RDWR | THUWB_PLATFORM_FILE_CREATE );
    thuwb_platform_filesystem.fwrite( fp, ( uint8* )&uwb_config, sizeof( uwb_config_t ) );
    thuwb_platform_filesystem.fclose( fp );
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
volatile unsigned short cmd_open_flag = 1;
uint8_t cmd_openflag( uint8_t argc, char* argv[] )
{
    if( argc == 2 )
    {
        if( argv[1][0] == '0' )
        {
						printf( "Now switch to transp-trans mode\r\n" );
            cmd_open_flag = 0;
        }
    }

    return B_CMD_RET_PASS;
}

extern uwb_config_t  uwb_config;
//$CFG PDOA GET
//$CFG PDOA PAR1 PAR2 PAR3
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

//$CFG SN GET
//$CFG SN PAR1
uint8_t cmd_sn(uint8_t argc, char* argv[])
{
	char buf[256];
	if (argc == 1) {
        read_uwb_config();
        sprintf(buf,"SN = %s\r\n",uwb_config.SN);
        b_cmd_put_str(buf);
        
    } else if (argc == 2) {
		if(!strcmp(argv[1],"GET"))
		{
			read_uwb_config();
			sprintf(buf,"SN = %s\r\n",uwb_config.SN);
			b_cmd_put_str(buf);
			
		}
		else
		{
			//todo �ж��ַ���ȫΪ����
			read_uwb_config();
			memcpy(uwb_config.SN,argv[1],13);
			wirte_uwb_config();
		}
	}else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}

//$CFG LIST
uint8_t cmd_list(uint8_t argc, char* argv[])
{
	extern b_cmd_t cmds[];
	uint8_t i =0;

	b_cmd_put_str("CMD LIST:\r\n");
	for(i=0;cmds[i].name != NULL;i++){
		b_cmd_put_str(cmds[i].name);
		b_cmd_put_str("\r\n");
	}
	return B_CMD_RET_PASS;
}

uint8_t cmd_deviceid(uint8_t argc, char* argv[])
{
    char buf[256];
    if(argc == 1)
	{
        read_uwb_config();
        sprintf(buf, "DEVICEID = %d\r\n", uwb_config.id);
        b_cmd_put_str(buf);
        
	} else if (argc == 2) {
        float par1=0;
		uint8_t ret = 0;
		ret += isFloat(argv[1],&par1);
		if(!ret){
			read_uwb_config();
            if (par1 < 1 || par1 > 20)
                return B_CMD_RET_FAIL;
			uwb_config.id = (short)par1;
			wirte_uwb_config();
		}else return B_CMD_RET_FAIL;
        
    } else return B_CMD_RET_FAIL;
    
    return B_CMD_RET_PASS;
}

uint8_t cmd_sofeware(uint8_t argc, char* argv[])
{
//    char buf[256];
//    sprintf(buf, "SOFTWARE VERSION a-t-nRF52840-000.01.02-dev-bi303\r\n");
    b_cmd_put_str(software);
    return B_CMD_RET_PASS;
}

uint8_t cmd_hardware(uint8_t argc, char* argv[])
{
    char buf[256];
    if(argc == 1) {
        read_uwb_config();
        sprintf(buf, "HARDWARE VERSION %s\r\n", uwb_config.HW);
        b_cmd_put_str(buf);
        
	} else if (argc == 2) {
        read_uwb_config();
		strcpy(uwb_config.HW, argv[1]);
		wirte_uwb_config();
        
    } else return B_CMD_RET_FAIL;
    
    return B_CMD_RET_PASS;
}

uint8_t cmd_proinfo(uint8_t argc, char* argv[])
{
    char buf[256];
    sprintf(buf, "\r\n*****************Product information*****************\r\n");
    b_cmd_put_str(buf);
//    sprintf(buf, "SOFTWARE VERSION a-t-nRF52840-000.01.02-dev-bi303\r\n");
    b_cmd_put_str(software);
    sprintf(buf, "HARDWARE VERSION %s\r\n", uwb_config.HW);
    b_cmd_put_str(buf);
    read_uwb_config();
    sprintf(buf, "SN = %s\r\n",uwb_config.SN);
    b_cmd_put_str(buf);
    sprintf(buf, "DEVICEID = %d\r\n", uwb_config.id);
    b_cmd_put_str(buf);
    sprintf(buf, "RANGECOEF = %d\r\n",uwb_config.rangeCoef);
    b_cmd_put_str(buf);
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
    sprintf(buf,"AOAOFFSET = %d\r\n",uwb_config.aoaOffset);
    b_cmd_put_str(buf);
    sprintf(buf, "PDOA1 = %d  PDOA2 = %d  PDOA3 = %d\r\n",uwb_config.pdoa1,uwb_config.pdoa2,uwb_config.pdoa3);
    b_cmd_put_str(buf);
    sprintf(buf, "***********************end***************************\r\n");
    b_cmd_put_str(buf);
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
    char buf[256];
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
        float par[36]=0;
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
    
char resswitch = 1; // Ĭ�ϴ򿪴��ڽ�����

uint8_t cmd_resswitch(uint8_t argc, char* argv[])
{
    if (argc == 2) {
		if (!strcmp(argv[1],"ON")) {
			resswitch = 1;
			
		} else if (!strcmp(argv[1],"OFF")) {
            resswitch = 0;
		}
	} else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
}

uint8_t cmd_asciiout(uint8_t argc, char* argv[])
{
    if (argc == 2) {
		if (!strcmp(argv[1],"ON")) {
			resswitch = 2;
			
		} else if (!strcmp(argv[1],"OFF")) {
            resswitch = 1;
		}
	} else return B_CMD_RET_FAIL;
	
	return B_CMD_RET_PASS;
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
            .name = "DEVICEID",
            .cb = (b_cmd_cb_t *)cmd_deviceid
    },
    {
            .name = "SW",
            .cb = (b_cmd_cb_t *)cmd_sofeware
    },
    {
            .name = "HW",
            .cb = (b_cmd_cb_t *)cmd_hardware
    },
    {
            .name = "PROINFO",
            .cb = (b_cmd_cb_t *)cmd_proinfo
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
            .name = "RESSWITCH",
            .cb = (b_cmd_cb_t *)cmd_resswitch
    },
    {
            .name = "ASCIIOUT",
            .cb = (b_cmd_cb_t *)cmd_asciiout
    },
    {
            .name = "OPENFLAG",
            .cb = (b_cmd_cb_t *)cmd_openflag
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

extern void uart_cmd_cb(const char ch);

static void send_one_byte_to_host( uint8_t ch )
{
    if( thuwb_platform_host_port.put ) thuwb_platform_host_port.put( 1, &ch );
    return;
}

void cmds_init(void)
{
	ring_buf_init(&uart_ring_buf,cmds_buff,sizeof(cmds_buff));
	//b_cmd_init(cmds,uart_cmd_cb);
	b_cmd_init(cmds, send_one_byte_to_host);
}

static bool uart_rx_pop(ring_buf_t *ring, uint8_t *ch, uint32_t *epoch)
{
    uint8_t nested;
    bool got;
    app_util_critical_region_enter(&nested);
    *epoch = uart_rx_gap_epoch;
    got = ring_buf_get(ring, ch, 1) == 1;
    app_util_critical_region_exit(nested);
    return got;
}

void cmds_task(void)
{
    static uint32_t last_epoch;
    uint8_t ch;
    uint32_t epoch;
    while (uart_rx_pop(&uart_ring_buf, &ch, &epoch))
    {
        if (epoch != last_epoch)
        {
            b_cmd_reset();
            last_epoch = epoch;
        }
        b_cmd_parse_char(ch);
        if (ota_requested || !cmd_open_flag) break;
    }
}

#define COMM_RX_FRAME_MAX (COMM_PKG_MIN_SIZE << 1)
#define COMM_RX_TIMEOUT_MS 120U
static uint8_t comm_rx_buf[COMM_RX_FRAME_MAX];
static uint16_t comm_rx_used;
static TickType_t comm_rx_started;

static void comm_rx_discard_first(TickType_t now)
{
    --comm_rx_used;
    memmove(comm_rx_buf, comm_rx_buf + 1, comm_rx_used);
    comm_rx_started = now;
}

static void comm_rx_parse_pending(TickType_t now,
                                  void (*cb)(uint8_t, uint8_t, uint8_t *))
{
    while (comm_rx_used)
    {
        uint16_t payload_and_crc;
        uint16_t total;
        uint16_t i;
        uint8_t crc;

        if (comm_rx_buf[0] != 0xeb)
        {
            comm_rx_discard_first(now);
            continue;
        }
        if (comm_rx_used < 2) break;
        if (comm_rx_buf[1] != 0x90)
        {
            comm_rx_discard_first(now);
            continue;
        }
        if (comm_rx_used < 4) goto incomplete;

        payload_and_crc = (uint16_t)comm_rx_buf[2] |
                          ((uint16_t)comm_rx_buf[3] << 8);
        total = payload_and_crc + 4U;
        if (payload_and_crc < 2U || total > COMM_RX_FRAME_MAX)
        {
            comm_rx_discard_first(now);
            continue;
        }
        if (comm_rx_used < total) goto incomplete;

        crc = (uint8_t)(comm_rx_buf[2] + comm_rx_buf[3]);
        for (i = 4; i < total - 1U; ++i) crc += comm_rx_buf[i];
        if (crc == comm_rx_buf[total - 1U])
        {
            cb(comm_rx_buf[4], (uint8_t)total, comm_rx_buf);
            comm_rx_used -= total;
            memmove(comm_rx_buf, comm_rx_buf + total, comm_rx_used);
            comm_rx_started = now;
        }
        else
        {
            comm_rx_discard_first(now);
        }
        continue;

incomplete:
        if ((TickType_t)(now - comm_rx_started) < pdMS_TO_TICKS(COMM_RX_TIMEOUT_MS))
            break;
        comm_rx_discard_first(now);
    }
}

// Consume complete protocol frames; an invalid candidate advances one byte.
uint8_t parse_comm_package(ring_buf_t *ring_buf_ptr,
                           void (*cb)(uint8_t, uint8_t, uint8_t *))
{
    static uint32_t last_epoch;
    uint8_t ch;
    uint32_t epoch;
    TickType_t now = xTaskGetTickCount();

    if (!ring_buf_ptr || !cb) return 0;
    while (uart_rx_pop(ring_buf_ptr, &ch, &epoch))
    {
        if (epoch != last_epoch)
        {
            comm_rx_used = 0;
            last_epoch = epoch;
        }
        if (comm_rx_used == 0) comm_rx_started = now;
        comm_rx_buf[comm_rx_used++] = ch;
        comm_rx_parse_pending(now, cb);
    }
    comm_rx_parse_pending(now, cb);
    return 0;
}
