/*! ----------------------------------------------------------------------------
 *  @file    uwbLib.c
 *  @brief   uwb ranging and directing lib
 *
 * @attention
 *
 * Copyright 2020 (c) Huayuen Ltd.
 *
 * All rights reserved.
 *
 * @author Huayuen
 */

#include "uwbLib.h"
#include "string.h"
#include "math.h"
#include <stdio.h>
#include <deca_device_api.h>
#include <deca_spi.h>
#include <deca_vals.h>
#include <port.h>
#include "exti.h"

typedef struct 
{
    char            role;
    signed char     verifyRes;

    char            SN[16];
    long            uID[4];

    dwt_config_t    uwbConfig;
    dwt_txconfig_t  uwbTxConfig;
    
    char*           uwbUserTxBuf;
    char*           uwbUserRxBuf;
    int             uwbUserDataNum;
    
    long            range;
    short           pdoa1;
    short           pdoa2;
    
    short           pdoaCal1;
    short           pdoaCal2;
} status;

status statusData = {
    .verifyRes    = -1,
    .role         = ROLE_LISENTER,

    .uwbConfig    = {
                    5, /* Channel number. */
                    DWT_PLEN_128, /* Preamble length. Used in TX only. */
                    DWT_PAC8, /* Preamble acquisition chunk size. Used in RX only. */
                    9, /* TX preamble code. Used in TX only. */
                    9, /* RX preamble code. Used in RX only. */
                    DWT_SFD_DW_8, /* 0 to use standard 8 symbol SFD, 1 to use non-standard 8 symbol, 2 for non-standard 16 symbol SFD and 3 for 4z 8 symbol SDF type */
                    DWT_BR_850K, /* Data rate. */
                    DWT_PHRMODE_STD, /* PHY header mode. */
                    DWT_PHRRATE_STD, /* PHY header rate. */
                    (129 + 8 - 8), /* SFD timeout (preamble length + 1 + SFD length - PAC size). Used in RX only. */
                    (DWT_STS_MODE_1_SDC), /* STS enabled */
                    DWT_STS_LEN_256, /* STS length see allowed values in Enum dwt_sts_lengths_e */
                    DWT_PDOA_M3 /* PDOA mode 3 */
    },
    
    .uwbTxConfig  = {
                    0x34, /* PG delay. */
                    0xfdfdfdfd, /* TX power. */
                    0x0 /*PG count*/   
    }
};

uwb_result uwbRes = {
    .flag         = FALSE,
    .firstFlag    = TRUE,
    .libVersion   = "00.00.02",
    .hwVersion    = "BI301-V1.00",
    .range        = 0,
    .aoa          = 0
};

typedef struct 
{
    char            frameType;
    char            frameNum;
    short           matchSN;
    long            SN;
    long            clkBias;
    short           aoa;
    char            userData[16];
    char            crc[2];
} uwb_msg;

uwb_msg tx_msg;
uwb_msg rx_msg;

void RFswitch(uint8_t mode)
{
    if (mode == 2) {
        VC1_L;     /* VC1 output low level */ 
        VC2_H;     /* VC2 output high level */ 
    } else {
        VC1_H;     /* VC1 output high level */ 
        VC2_L;     /* VC2 output low level */ 
    }
}


#define UUS_TO_DWT_TIME 63898
#define SPEED_OF_LIGHT   (299702547)

#define SHA256_ROTL(a,b) (((a>>(32-b))&(0x7fffffff>>(31-b)))|(a<<b))
#define SHA256_SR(a,b) ((a>>b)&(0x7fffffff>>(b-1)))

#define SHA256_Ch(x,y,z) ((x&y)^((~x)&z))
#define SHA256_Maj(x,y,z) ((x&y)^(x&z)^(y&z))
#define SHA256_E0(x) (SHA256_ROTL(x,30)^SHA256_ROTL(x,19)^SHA256_ROTL(x,10))
#define SHA256_E1(x) (SHA256_ROTL(x,26)^SHA256_ROTL(x,21)^SHA256_ROTL(x,7))
#define SHA256_O0(x) (SHA256_ROTL(x,25)^SHA256_ROTL(x,14)^SHA256_SR(x,3))
#define SHA256_O1(x) (SHA256_ROTL(x,15)^SHA256_ROTL(x,13)^SHA256_SR(x,10))

char* str_SHA256(const char* str, long long length, char* sha256) 
{
    char pp[64];
    char *ppend;
    long l, i, W[64], T1, T2, A, B, C, D, E, F, G, H, H0, H1, H2, H3, H4, H5, H6, H7;
    H0 = 0x6a09e667, H1 = 0xbb67ae85, H2 = 0x3c6ef372, H3 = 0xa54ff53a;
    H4 = 0x510e527f, H5 = 0x9b05688c, H6 = 0x1f83d9ab, H7 = 0x5be0cd19;
    long K[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
            0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
            0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
            0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
            0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
            0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2,
    };

    l = 64;
    for (i = 0; i < length; pp[i + 3 - 2 * (i % 4)] = str[i], i++);
    for (pp[i + 3 - 2 * (i % 4)] = 128, i++; i < l; pp[i + 3 - 2 * (i % 4)] = 0, i++);
    *((long*)(pp + l - 4)) = length << 3;
    *((long*)(pp + l - 8)) = length >> 29;

    char *p = pp;
    for (ppend = p + l; p < ppend; p += 64) {
        for (i = 0; i < 16; W[i] = ((long*)p)[i], i++);
        for (i = 16; i < 64; W[i] = (SHA256_O1(W[i - 2]) + W[i - 7] + SHA256_O0(W[i - 15]) + W[i - 16]), i++);
        A = H0, B = H1, C = H2, D = H3, E = H4, F = H5, G = H6, H = H7;
        for (i = 0; i < 64; i++) {
            T1 = H + SHA256_E1(E) + SHA256_Ch(E, F, G) + K[i] + W[i];
            T2 = SHA256_E0(A) + SHA256_Maj(A, B, C);
            H = G, G = F, F = E, E = D + T1, D = C, C = B, B = A, A = T1 + T2;
        }
        H0 += A, H1 += B, H2 += C, H3 += D, H4 += E, H5 += F, H6 += G, H7 += H;
    }

    *(long *)sha256 = H0;
    *(long *)(sha256 + 4) = H1;
    *(long *)(sha256 + 8) = H2;
    *(long *)(sha256 + 12) = H3;
    *(long *)(sha256 + 16) = H4;
    *(long *)(sha256 + 20) = H5;
    *(long *)(sha256 + 24) = H6;
    *(long *)(sha256 + 28) = H7;
    return sha256;
}

void dataSort(short *data, int num)
{
    for (int i = 0; i < num; i++) {
        for (int j = i + 1; j < num; j++) {
            if (data[i] > data[j]) {
                short tmp = data[j];
                data[j] = data[i];
                data[i] = tmp;
            }
        }
    }
}

int uwbLib_parameter(char *authCode, char role, char *SN, char preambleLen, char dataRate, char stsLen, char pdoaMode, short pdoaCal1, short pdoaCal2, char *txbuf, char *rxbuf) {
   
//    long *u_id = (long *)0x0050084C;

//  for generate authcode  //
//    long u_id[4] = //{0x049CF62D,0xFFFFFF09,0xFFFF0037,0xFFFF0011};
//                   {0x049CF62D,0xFFFFFF09,0xFFFF0013,0xFFFF0010};
/////////////////////////////      

    char verifyCode[32];
    char originCode[64];
    
    statusData.uID[0] = 0x01;//u_id[0];
    statusData.uID[1] = 0x23;//u_id[1];
    statusData.uID[2] = 0x45;//u_id[2];
    statusData.uID[3] = 0x67;//u_id[3];    
//    sprintf(originCode, "H%08lxua%08lxYu%08lxe%08lxn", u_id[0], u_id[1], u_id[2], u_id[3]);
//    str_SHA256(originCode, 39, verifyCode);
    
//    printf("generate authcode\n0x%08lX, 0x%08lX, 0x%08lX, 0x%08lX,\n0x%08lX, 0x%08lX, 0x%08lX, 0x%08lX\r\n", 
//          ((long *)verifyCode)[0], ((long *)verifyCode)[1], ((long *)verifyCode)[2], ((long *)verifyCode)[3],
//          ((long *)verifyCode)[4], ((long *)verifyCode)[5], ((long *)verifyCode)[6], ((long *)verifyCode)[7]);
    
    statusData.verifyRes = 0;//memcmp(verifyCode, authCode, 32);
    if (statusData.verifyRes != 0) {
        return -1;
    }
    
    if (role == ROLE_TAG) {
        statusData.role = ROLE_TAG;
    } else if (role == ROLE_ANCHOR) {
        statusData.role = ROLE_ANCHOR;
    } else if (role == ROLE_LISENTER) {
        statusData.role = ROLE_LISENTER;
    } else {
        return -2;
    }
    
    memcpy(statusData.SN, SN, 16);

    if (preambleLen == DWT_PLEN_72) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_72;
    } else if (preambleLen == DWT_PLEN_32) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_32;
    } else if (preambleLen == DWT_PLEN_64) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_64;
    } else if (preambleLen == DWT_PLEN_128) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_128;
    } else if (preambleLen == DWT_PLEN_256) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_256;
    } else if (preambleLen == DWT_PLEN_512) {
        statusData.uwbConfig.txPreambLength = DWT_PLEN_512;
    } else {
        return -4;
    }

    if (dataRate == DWT_BR_850K) {
        statusData.uwbConfig.dataRate = DWT_BR_850K;
    } else if (dataRate == DWT_BR_6M8) {
        statusData.uwbConfig.dataRate = DWT_BR_6M8;
    } else {
        return -5;
    }

    if (stsLen == DWT_STS_LEN_32) {
        statusData.uwbConfig.stsLength = DWT_STS_LEN_32;
    } else if (stsLen == DWT_STS_LEN_64) {
        statusData.uwbConfig.stsLength = DWT_STS_LEN_64;
    } else if (stsLen == DWT_STS_LEN_128) {
        statusData.uwbConfig.stsLength = DWT_STS_LEN_128;
    } else if (stsLen == DWT_STS_LEN_256) {
        statusData.uwbConfig.stsLength = DWT_STS_LEN_256;
    } else if (stsLen == DWT_STS_LEN_512) {
        statusData.uwbConfig.stsLength = DWT_STS_LEN_512;
    } else {
        return -6;
    }

    if (pdoaMode == DWT_PDOA_M0) {
        statusData.uwbConfig.pdoaMode = DWT_PDOA_M0;
    } else if (pdoaMode == DWT_PDOA_M1) {
        statusData.uwbConfig.pdoaMode = DWT_PDOA_M1;
    } else if (pdoaMode == DWT_PDOA_M3) {
        statusData.uwbConfig.pdoaMode = DWT_PDOA_M3;
    } else {
        return -7;
    }
    
    statusData.pdoaCal1 = pdoaCal1;
    statusData.pdoaCal2 = pdoaCal2;
    
    statusData.uwbUserTxBuf = txbuf;
    statusData.uwbUserRxBuf = rxbuf;
    
    statusData.uwbUserRxBuf[0]  = 0xAA;
    statusData.uwbUserRxBuf[1]  = 0x55;
    statusData.uwbUserRxBuf[2]  = 0xA5;
    statusData.uwbUserRxBuf[3]  = 0x5A;
    statusData.uwbUserRxBuf[4]  = 0x00;
    statusData.uwbUserRxBuf[5]  = 0x00;
    statusData.uwbUserRxBuf[6]  = 0x00;
    statusData.uwbUserRxBuf[7]  = 0x0D;
    statusData.uwbUserRxBuf[8]  = 0x0A;
    statusData.uwbUserRxBuf[9]  = 0x0D;
    statusData.uwbUserRxBuf[10] = 0x0A;
    
    return 0;
}

double test[20];
int8_t testcnt = 0;
long delaytxtime = 0;
long clkBias1, clkBias2;// clkBias1 is local, clkBias2 is matchmodule.
long long txtime, rxtime = 0;

short rangebuf[MEASURE_CNT_MAX];
short pdoa1[MEASURE_CNT_MAX];
short pdoa2[MEASURE_CNT_MAX];
int   recpoint = 0;

dwt_rxdiag_t diagData;
short ipatovPower[MEASURE_CNT_MAX];

//void RFswitch()
//{
//    
//}

void calculate_range_aoa(void)
{
    dataSort(pdoa1, (rx_msg.frameNum + 1) / 2);
    dataSort(pdoa2, (rx_msg.frameNum + 1) / 2);

    // aoa
    statusData.pdoa1 = pdoa1[(rx_msg.frameNum + 1) / 4] + statusData.pdoaCal1;
    if (statusData.pdoa1 > 6434) statusData.pdoa1 -= 12868;
    if (statusData.pdoa1 < -6434) statusData.pdoa1 += 12868;
    statusData.pdoa2 = pdoa2[(rx_msg.frameNum + 1) / 4] + statusData.pdoaCal2;
    if (statusData.pdoa2 > 6434) statusData.pdoa2 -= 12868;
    if (statusData.pdoa2 < -6434) statusData.pdoa2 += 12868;

//    double phi3 = statusData.pdoa2 - statusData.pdoa1;
////    double phimax = (fabs(statusData.pdoa2) > fabs(statusData.pdoa1))? fabs(statusData.pdoa2) : fabs(statusData.pdoa1);
//    if (fabs(phi3) > 6500 /*&& phimax > 4500*/) { // > 0.7 * pi
//        if (fabs(statusData.pdoa2) > fabs(statusData.pdoa1)) {
//            if (statusData.pdoa2 > 0) {
//                statusData.pdoa2 = statusData.pdoa2 - 12868;
//            } else {
//                statusData.pdoa2 = statusData.pdoa2 + 12868;
//            }
//        } else {
//            if (statusData.pdoa1 > 0) {
//                statusData.pdoa1 = statusData.pdoa1 - 12868;
//            } else {
//                statusData.pdoa1 = statusData.pdoa1 + 12868;
//            }
//        }
//    }
//    
//    if (statusData.pdoa1 > 5000 && statusData.pdoa2 > 5000) {
//        statusData.pdoa1 -= 12868;
//        statusData.pdoa2 -= 12868;
//    }

////// 0609 ///////
    if (uwbRes.firstFlag) {
        uwbRes.firstFlag = FALSE;
    } else {
        int diff1 = abs(statusData.pdoa1 - uwbRes.pdoa1);
        int diff2 = 0;
        if (abs(statusData.pdoa1) > 5000 || diff1 > 6000) {
            if (statusData.pdoa1 > 0) {
                diff2 = abs(statusData.pdoa1 - 12868 - uwbRes.pdoa1);
                if (diff2 < diff1) {
                    statusData.pdoa1 -= 12868; 
                }
            } else {
                diff2 = abs(statusData.pdoa1 + 12868 - uwbRes.pdoa1);
                if (diff2 < diff1) {
                    statusData.pdoa1 += 12868;
                }
            }
        }
        diff1 = abs(statusData.pdoa2 - uwbRes.pdoa2);
        if (abs(statusData.pdoa2) > 5000 || diff1 > 6000) {
            if (statusData.pdoa2 > 0) {
                diff2 = abs(statusData.pdoa2 - 12868 - uwbRes.pdoa2);
                if (diff2 < diff1) {
                    statusData.pdoa2 -= 12868; 
                }
            } else {
                diff2 = abs(statusData.pdoa2 + 12868 - uwbRes.pdoa2);
                if (diff2 < diff1) {
                    statusData.pdoa2 += 12868;
                }
            }
        }
    }


            

    uwbRes.pdoa1 = statusData.pdoa1;
    uwbRes.pdoa2 = statusData.pdoa2;
    
    // record pre aoa
    short preaoa = uwbRes.aoa;
    uwbRes.aoa = (atan2(sqrt(3) * (double)statusData.pdoa1, 2 * (double)statusData.pdoa2 - (double)statusData.pdoa1))/3.1415926535*180;
    //                printf("aoa %d pdoa1 %5d pdoa2 %5d\r\n", uwbRes.aoa, statusData.pdoa1, statusData.pdoa2);

//    printf("**plog** %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d %d\r\n", 
//            pdoa1[0], pdoa1[1], pdoa1[2], pdoa1[3], pdoa1[4], pdoa1[5], pdoa1[6], pdoa1[7], pdoa1[8], pdoa1[9], pdoa1[10], pdoa1[11], pdoa1[12], pdoa1[13], pdoa1[14], pdoa1[15],
//            pdoa2[0], pdoa2[1], pdoa2[2], pdoa2[3], pdoa2[4], pdoa2[5], pdoa2[6], pdoa2[7], pdoa2[8], pdoa2[9], pdoa2[10], pdoa2[11], pdoa2[12], pdoa2[13], pdoa2[14], pdoa2[15]);
    
    long acc = 0;
    int accnum = 0;
    for (int i = 1; i < recpoint - 1; i++) {
        if (rangebuf[i] != 0) {
            acc += rangebuf[i];
            accnum ++;
        }
    }
    uwbRes.range = (float)acc / accnum;
    
    dataSort(ipatovPower, rx_msg.frameNum);
    uwbRes.power = 10 * log10((double)ipatovPower[rx_msg.frameNum / 2] * 180) - 122 + dwt_get_dgcdecision() * 6;
}

static void tx_ok_cb(const dwt_cb_data_t *cb_data)
{
    if (statusData.role == ROLE_TAG)
        control_led_red_pin(2);
}

static void rx_ok_cb(const dwt_cb_data_t *cb_data)
{
//    int goodSts = 0; /* Used for checking STS quality in received signal */
//    int16_t stsQual; /* This will contain STS quality index */

    (void)cb_data;
    rxtime = 0;

    uint16_t frame_len = dwt_getframelength();
    if (/*((goodSts = dwt_readstsquality(&stsQual)) >= 0) && */(frame_len < 128)) {
        dwt_readrxdata((uint8_t *)&rx_msg, frame_len, 0);
        
        uwbRes.offset = dwt_readclockoffset();
        if (statusData.role == ROLE_TAG && rx_msg.frameType == 0x16) {
            dwt_readdiagnostics(&diagData);
            
            dwt_readrxtimestamp((uint8_t *)&rxtime);
            if (rx_msg.frameNum == tx_msg.frameNum) {
                clkBias1 = rxtime - txtime;
                clkBias2 = rx_msg.clkBias;
                // switch rf
                if (tx_msg.frameNum % 2 == 1) {
                    pdoa2[(recpoint - 1) / 2] = dwt_readpdoa();
                    RFswitch(1);
//                    printf("phiR2: %4d \r\n", pdoa2[(recpoint - 1) / 2]);
                } else {
                    pdoa1[recpoint / 2] = dwt_readpdoa();
                    RFswitch(2);
//                    printf("phiR1: %4d ", pdoa1[(recpoint - 1) / 2]);
                }
                // calc range 
                if (clkBias2) {
                    float clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1 << 26);
                    float tof = ((clkBias1 - clkBias2 * (1 - clockOffsetRatio)) / 2.0 - 16385) * DWT_TIME_UNITS;
                    float distance = tof * SPEED_OF_LIGHT * 1000 - 242;
                    rangebuf[recpoint] = (short)distance;                   
                }
                ipatovPower[recpoint] = diagData.ipatovPower;
                // recv user data
                if (rx_msg.frameNum == 0) {
                    statusData.uwbUserDataNum = *(short *)(rx_msg.userData + 4);
                    if (statusData.uwbUserDataNum > 256) statusData.uwbUserDataNum = 0;
                }
                if (rx_msg.frameNum * 16 < (statusData.uwbUserDataNum + 11))
                    memcpy(statusData.uwbUserRxBuf + tx_msg.frameNum * 16, rx_msg.userData, 16);              
                
            } else {
                tx_msg.clkBias = 0;
            }
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
            return;

        } else if (statusData.role == ROLE_ANCHOR && (rx_msg.frameType == 0x10 || rx_msg.frameType == 0x11)) {
            dwt_readdiagnostics(&diagData);
            
            dwt_readrxtimestamp((uint8_t *)&rxtime);
            delaytxtime = ((rxtime + (1200 * UUS_TO_DWT_TIME)) >> 8) & 0xFFFFFF00;

            dwt_setdelayedtrxtime(delaytxtime);      
            tx_msg.frameNum = rx_msg.frameNum;
            clkBias1 = rxtime - txtime;
            clkBias2 = rx_msg.clkBias;
            txtime = (long long)delaytxtime << 8;
            tx_msg.clkBias = txtime - rxtime;
            memcpy(tx_msg.userData ,statusData.uwbUserTxBuf + tx_msg.frameNum * 16, 16);
  
            //response fot tag 
            if (rx_msg.frameType == 0x10) {
                dwt_writetxdata(sizeof(tx_msg) - 2, (uint8_t *)&tx_msg, 0);
                dwt_writetxfctrl(sizeof(tx_msg), 0, 1);
                if(dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS) {
                    dwt_writesysstatuslo(0xFFFFFFFF);
                    dwt_rxenable(DWT_START_RX_IMMEDIATE);
                }
            } else {
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
            }
            
            recpoint ++;
            if (recpoint >= MEASURE_CNT_MAX - 1) {
                recpoint = MEASURE_CNT_MAX - 1;
            }
            
            if (rx_msg.frameNum == 0) {
                for (int i = 0; i < MEASURE_CNT_MAX; i++) {
                    rangebuf[i] = pdoa1[i] = pdoa2[i] = 0;
                }
                recpoint = 0;
                // clear user data
                statusData.uwbUserRxBuf[0]  = 0xAA;
                statusData.uwbUserRxBuf[1]  = 0x55;
                statusData.uwbUserRxBuf[2]  = 0xA5;
                statusData.uwbUserRxBuf[3]  = 0x5A;
                statusData.uwbUserRxBuf[4]  = 0x00;
                statusData.uwbUserRxBuf[5]  = 0x00;
                statusData.uwbUserRxBuf[6]  = 0x00;
                statusData.uwbUserRxBuf[7]  = 0x0D;
                statusData.uwbUserRxBuf[8]  = 0x0A;
                statusData.uwbUserRxBuf[9]  = 0x0D;
                statusData.uwbUserRxBuf[10] = 0x0A;
//                uwbRes.range = uwbRes.aoa = uwbRes.pdoa1 = uwbRes.pdoa2 = 0;
                uwbRes.flag = FALSE;
            }
            // swtich rf
            if (rx_msg.frameNum % 2 == 1) {
                pdoa2[(recpoint - 1) / 2] = dwt_readpdoa();
                RFswitch(1);
            } else {
                pdoa1[recpoint / 2] = dwt_readpdoa();
                RFswitch(2);
            }
            
            // range & aoa

            if (clkBias2) {
                float clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1 << 26);
                float tof = ((clkBias1 - clkBias2 * (1 - clockOffsetRatio)) / 2.0 - 16385) * DWT_TIME_UNITS;
                float distance = tof * SPEED_OF_LIGHT * 1000 - 242;              
                rangebuf[recpoint] = (short)distance;           
                
            }
            ipatovPower[recpoint] = diagData.ipatovPower;
            
            // recv user data
            if (rx_msg.frameNum == 0) {
                statusData.uwbUserDataNum = *(short *)(rx_msg.userData + 4);
                if (statusData.uwbUserDataNum > 256) statusData.uwbUserDataNum = 0;
            }

            if (recpoint * 16 < (statusData.uwbUserDataNum + 11))
                memcpy(statusData.uwbUserRxBuf + recpoint * 16, rx_msg.userData, 16);    
            
            // last frame , calc range & aoa
            if (rx_msg.frameType == 0x11) {

                RFswitch(1);
                
                calculate_range_aoa();
                
                uwbRes.flag = TRUE;
            }

            return;
        }      
    }  
    
    dwt_rxenable(DWT_START_RX_IMMEDIATE);        
}

static void rx_err_cb(const dwt_cb_data_t *cb_data)
{
    (void)cb_data;
    dwt_rxenable(DWT_START_RX_IMMEDIATE);
}

int uwbLib_init(char *authCode, char role, char *SN, char preambleLen, char dataRate, char stsLen, char pdoaMode, short pdoaCal1, short pdoaCal2, char *uwbUserTxBuf, char *uwbUserRxBuf) 
{
    int ret = uwbLib_parameter(authCode, role, SN, preambleLen, dataRate, stsLen, pdoaMode, pdoaCal1, pdoaCal2, uwbUserTxBuf, uwbUserRxBuf);
    if (ret != 0) {
        return ret;
    }
    
    control_led_red_pin(1);
    Sleep(500);
    control_led_red_pin(0);
    control_red_green_pin(1);    
    control_red_green_pin(0); 
    
    RFswitch(1);

    reset_DWIC();
    Sleep(2);
    if (dwt_probe() != DWT_SUCCESS) {
        return -101;
    }
        
    unsigned char checkcnt = 0;
    do {
        checkcnt++;
    } while (!dwt_checkidlerc() && checkcnt < 50);
    
    if (checkcnt >= 50) {
//        return -102;    
    }
        
    if (dwt_initialise(DWT_DW_IDLE /*| DWT_READ_OTP_PID*/) == DWT_ERROR) {
        return -103;
    }
        
    if (dwt_configure(&statusData.uwbConfig)) {
        return -104;
    }
        
    dwt_configuretxrf(&statusData.uwbTxConfig);
        
    dwt_setcallbacks(tx_ok_cb, rx_ok_cb, rx_err_cb, rx_err_cb, NULL, NULL);

    dwt_setinterrupt(DWT_INT_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_ERR | DWT_INT_TXFRS_BIT_MASK, 0, DWT_ENABLE_INT);

    dwt_writesysstatuslo(DWT_INT_RCINIT_BIT_MASK | DWT_INT_SPIRDY_BIT_MASK);
    
    dwt_configciadiag(DW_CIA_DIAG_LOG_ALL);

    port_set_dwic_isr(dwt_isr);
    
    dwt_setrxtimeout(0);
    dwt_setpreambledetecttimeout(0);
    dwt_setrxaftertxdelay(0);
    
    
    ret = 0;
    recpoint = 0;
    
    // anchor do not run uwbLib_start()
    if (statusData.role == ROLE_ANCHOR) {
        dwt_writesysstatuslo(0xFFFFFFFF);
        dwt_forcetrxoff();
        
        tx_msg.frameType = 0x16;
        tx_msg.frameNum = 0;
        // TODO  fill the SN
        tx_msg.SN = 2;
        tx_msg.matchSN = 1;
        txtime = 0;
        tx_msg.clkBias = 0;
        tx_msg.aoa = 0;
        memcpy(tx_msg.userData, statusData.uwbUserTxBuf, 16);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }
    
    return ret;
}

int uwbLib_start(int measureCnt, float *accData, float *gyroData, char mode) 
{
    long long systime = 0;
    recpoint = 0;
    measureCnt += 1;
    if (measureCnt > MEASURE_CNT_MAX) {
        measureCnt = MEASURE_CNT_MAX;
        return -301;
    }
    if (statusData.verifyRes != 0) {
        return -1;
    }

    for (int i = 0; i < MEASURE_CNT_MAX; i++) {
        rangebuf[i] = pdoa1[i] = pdoa2[i] = 0;
    }
    uwbRes.range = 0;
    uwbRes.flag = FALSE;
    statusData.uwbUserDataNum = 0;
    
    if (statusData.role == ROLE_TAG) {
        tx_msg.frameType = 0x10;
        tx_msg.frameNum = 0;
        // TODO  fill the SN
        tx_msg.SN = 1;
        tx_msg.matchSN = 2;
        tx_msg.clkBias = 0;
        tx_msg.aoa = 0;
        
        // clear user data
        statusData.uwbUserRxBuf[0]  = 0xAA;
        statusData.uwbUserRxBuf[1]  = 0x55;
        statusData.uwbUserRxBuf[2]  = 0xA5;
        statusData.uwbUserRxBuf[3]  = 0x5A;
        statusData.uwbUserRxBuf[4]  = 0x00;
        statusData.uwbUserRxBuf[5]  = 0x00;
        statusData.uwbUserRxBuf[6]  = 0x00;
        statusData.uwbUserRxBuf[7]  = 0x0D;
        statusData.uwbUserRxBuf[8]  = 0x0A;
        statusData.uwbUserRxBuf[9]  = 0x0D;
        statusData.uwbUserRxBuf[10] = 0x0A;
        
        int userDataCnt = 2 + (*(short *)(statusData.uwbUserTxBuf + 4)) / 16;
        
        while (recpoint < measureCnt) {
            dwt_writesysstatuslo(0xFFFFFFFF);
            dwt_forcetrxoff();
            
            systime = (long long)dwt_readsystimestamphi32() << 8;
            delaytxtime = ((systime + (400 * UUS_TO_DWT_TIME)) >> 8) & 0xFFFFFF00;
            dwt_setdelayedtrxtime(delaytxtime);
            txtime = (long long)delaytxtime << 8;
            tx_msg.clkBias = (rxtime)? txtime - rxtime : 0;
            
            if (tx_msg.frameNum < userDataCnt) {
                memcpy(tx_msg.userData, statusData.uwbUserTxBuf + tx_msg.frameNum * 16, 16);
            }
            //for rangeCnt test
            memcpy(tx_msg.userData, statusData.uwbUserTxBuf, 4);
            
            dwt_writetxdata(sizeof(tx_msg) - 2, (uint8_t *)&tx_msg, 0);
            dwt_writetxfctrl(sizeof(tx_msg), 0, 1);

            if (dwt_starttx(DWT_START_TX_DELAYED | DWT_RESPONSE_EXPECTED) != DWT_SUCCESS) {
                dwt_writesysstatuslo(0xFFFFFFFF);
                dwt_rxenable(DWT_START_RX_IMMEDIATE);
            }
            rxtime = 0;

            nrf_delay_us(2300);
                           
            if (recpoint == measureCnt - 2) { // send last 0x11 frame
                tx_msg.frameType = 0x11;
            } else if (recpoint == measureCnt - 1) { // not send ,last time ,only calculate
                calculate_range_aoa();
                uwbRes.flag = TRUE; 
            } 
            
            tx_msg.frameNum ++;
            recpoint ++;
        }

    } else {        
        return -201; // anchor or other role ,do not run uwbLib_start()
    }
//    control_led_red_pin(0);
//    control_red_green_pin(0);
    
    return 0;
}

int uwbLib_callback(void) {
//    __set_PRIMASK(1);
//    if (statusData.verifyRes != 0) {
//        return -1;
//    }
    process_deca_irq();
//    __set_PRIMASK(0);
//    if (uwbRes.flag) {
//        return 2;
//    } else {
//        return 0;
//    }
}
