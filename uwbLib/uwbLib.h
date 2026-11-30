#ifndef UWB_LIB_H
#define UWB_LIB_H

#include "deca_device_api.h"


/**************************************************************************
* Global variables
**************************************************************************/
#define ROLE_LISENTER   0
#define ROLE_TAG        1
#define ROLE_ANCHOR     2

#define UWB_USER_DATA_LEN 256

#define MEASURE_CNT_MAX 128

static volatile uint8_t sdr_prescale;

typedef struct
{
    char            frameNumber;                          // 
    char            axisX[2]; 
    char            axisY[2]; 
    char            axisZ[2]; 
    char            batteryLevel; 						//
    char            posInterval;
    char            alarmStatus;           			    //
    char            refAnchorMAC[6]; 						//
    //uint8 rsv[2]; 						//

} ble_position_frame_t ;

typedef struct
{
    char            flag;
    char            firstFlag;
    char            libVersion[10];
    char            hwVersion[14];
    short           range;
    short           aoa;
    short           power;
    
    // for calibration
    short           pdoa1;
    short           pdoa2;
    short           offset;
} uwb_result;

extern uwb_result uwbRes;


/*! ------------------------------------------------------------------------------------------------------------------
 * @fn    uwbLib_init()
 * @brief this function init the uwbLib
 *
 * input parameters
 * @param authCode     - the authCode, the uwbLib will read the chip u_id by itself and verify whether the authCode is correct.
 * @param role         - role (
 *                           ROLE_TAG      actively initiates measurement, used for remote.
 *                           ROLE_ANCHOR   is waiting for ROLE_TAG signal, used for host.
 *                       )
 * @param SN           - product SN
 * @param preambleLen  - uwb preamble length (
 *                           DWT_PLEN_72 
 *                           DWT_PLEN_32
 *                           DWT_PLEN_64
 *                           DWT_PLEN_128
 *                           DWT_PLEN_256
 *                           DWT_PLEN_512
 *                       )
 * @param dataRate     - uwb data rate (
 *                           DWT_BR_850K
 *                           DWT_BR_6M8
 *                       )
 * @param stsLen       - uwb sts length (
 *                           DWT_STS_LEN_32
 *                           DWT_STS_LEN_64
 *                           DWT_STS_LEN_128
 *                           DWT_STS_LEN_256
 *                           DWT_STS_LEN_512
 *                       )
 * @param pdoaMode     - uwb pdoa mode (
 *                           DWT_PDOA_M0
 *                           DWT_PDOA_M1
 *                           DWT_PDOA_M3
 *                       )
 * @param pdoaCal1     - pdoa1 calibration
 * @param pdoaCal2     - pdoa2 calibration
 * @param uwbUserTxBuf - user tx data buffer, length <= UWB_USER_DATA_LEN
 * @param uwbUserRxBuf - user rx data buffer, length <= UWB_USER_DATA_LEN
 *
 * output parameters
 * @return           0 - initialization correct
 *                  -1 - authCode verify failed
 *                  -2 - illegal role parameter
 *                  -4 - illegal preamble length
 *                  -5 - illegal data rate
 *                  -6 - illegal sts length
 *                  -7 - illegal pdoa mode
 *                -101 - uwb chip not found
 *                -102 - uwb chip can not into idle state
 *                -103 - uwb chip init error
 *                -104 - uwb chip configure error
 */
extern int uwbLib_init(char *authCode, char role, char *SN, char preambleLen, char dataRate, char stsLen, char pdoaMode, short pdoaCal1, short pdoaCal2, char *uwbUserTxBuf, char *uwbUserRxBuf);

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn    uwbLib_start()
 * @brief this function only for ROLE_TAG to start uwb measure
 *
 * input parameters
 * @param 
 * @param 
 *
 * output parameters
 * @return           0 - measurement start sucess
 *                  -1 - authCode verify failed
 *                -201 - role error,  only ROLE_TAG can run this funcion
 *                -301 - measureCnt too large (> MEASURE_CNT_MAX)
 */
extern int uwbLib_start(int measureCnt, float *accData, float *gyroData, char mode);

/*! ------------------------------------------------------------------------------------------------------------------
 * @fn    uwbLib_callback()
 * @brief this function is uwbLib callback
 *
 * output parameters
 * @return           0 - other event
 *                   1 - uwb measuring
 *                   2 - measruement completed
 */
extern int uwbLib_callback(void);

#endif
