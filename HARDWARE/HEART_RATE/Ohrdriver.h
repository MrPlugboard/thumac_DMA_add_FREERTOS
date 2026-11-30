
/**************************************************************************//**
 * @brief Implementation ohrl driver
 * @version 0.1.24  for 25hz acc
 ******************************************************************************
 * @section License
 * <b>(C) Copyright 2016 OhrAccurate Labs, http://www.OhrAccurate.com</b>
 *******************************************************************************
 *
 * This file is licensed under the OhrAccurate License Agreement. See the file
 * "OhrAccurate_License_Agreement.txt" for details. Before using this software for
 * any purpose, you must agree to the terms of that agreement.
 *
 ******************************************************************************/
 
#ifndef _OHRL_H_ 
#define _OHRL_H_ 

#include <math.h>
#include <stddef.h>
#include <stdlib.h>
#include <stdbool.h>
#include <string.h>
#include "stdint.h"
#include "types.h"

#define SAMPLERATE_PEDO   26

#define OHRL_ON		1
#define OHRL_OFF 	0
#define ENABLE_HANDUP_DETECTION	
#define OHRL_CURRENT_CHANGED		1
#define OHRL_CURRENT_NOTCHANGE	0

#define OHRL_ENCRYPT_CHECK_FAIL	1
#define OHRL_ENCRYPT_CHECK_PASS	0
#define OHRL_ENCRYPT_DEVICEID_ERROR 2
#define OHRL_ENCRYPT_LENGTH	    42

#define OHRL_SPO2_CHECKINV_DEFAULT   (60*10)
//#define OHRLRUN_NODATA				  0

/* ohr output:hr data structure. */
typedef struct {
	uint8_t heartrate;		// heart rate,  30 to 220
	int8_t quality;				// -30 to 30, the bigger the beter 
	uint8_t onwrist;      //0 - on wrist, >0  - off wrist	
	int16_t ppg_g;          //ppg green value  
	int16_t spo2_ir;        //ppg ir value
	int16_t spo2_r;         //ppg r value
	int16_t wrist_ir;       //ir value for wrist off check
	uint16_t ppg_g_maxmin;  //the change value of ppg green within 1.5sec    
	uint16_t ir_maxmin;   //the change value of wrist off ir
	uint8_t snr_g;         //snr of ppg green, output at snr test mode
	uint8_t snr_ir;        //snr of spo2 ir, output at snr test mode
	uint8_t snr_r;         //snr of spo2 r, output at snr test mode
} type_OHRL_output;


extern type_OHRL_output  OHRL_data;			

/**@brief data process at ohr data ready 
 *
 * @details    this function put data into FIFO of ohr raw data, and run led gain control.
 * @note       call this function at si1171 data ready event !
 * @param[in]  OHRfifo     fifo of 16hz ohr raw data,
               ACCfifo     fifo of 25hz acc raw data,   
 * @retval     BIT7 = 1 		ohr mode changed, need restart ppg sensor
 * 						 BIT1 = 1     change current of ir and r
               BIT0 = 1     change current of green
 */ 

uint8_t OHRL_IrqDatatProcess(typ_fifodata * OHRfifo,typ_fifodata * ACCfifo);

//uint8_t OHRL_SLIrqDatatProcess(type_OHRL_input  *raw_instack);

/**@brief get ohr current value.
 *
 * @details  
 * @note       
 * @retval     current value for OHR LED    
 */ 
uint8_t OHRL_GetLEDcurrent_G(void);
uint16_t OHRL_GetLEDcurrent_SPO2(void);
uint32_t OHRL_GetLEDcurrent_Total(void);

/**@brief     run ohr algorithm.
 *
 * @details   this function gets data from FIFO of ohr raw data, and run ohr algorithm, including pedometer function if it 
 *            is enabled, content of OHRL_data and PedoSummary is updated after ohr algorithm
 *            if no data in the FIFO, it returns immediately.
 * @note      call this function at main loop.  
 * @retval    OHRLLRUN_NODATA  there is no data in the FIFO which store the ohr raw data
 *            OHRLLRUN_HANDLED all data in the FIFO are handled, OHRL_data updated
 *            OHRLLRUN_NOENCRYPT	no encryption, algorithm is broken
 */
 void  OHRL_algorithm(uint32_t secount);// second of day, set to zero at 00:00

/**@brief get string of ohrl version  
 *
 * @details   
 * @note                    
 * @retval    pointer of ohrl version  
							 the verion is a string AA.BB.CC.DD, where
							AA -  80~  means special verion for interface test
										00 to 10  normal release
							BB -  AFE version
										05 for si1181                        										
							CC -  verion of ohrl library
							DD -  verion of ohrl library	
 */
char *OHRL_GetOHRLVERSION(void);

/**@brief get string of ohr build version  
 *
 * @details   
 * @note                    
 * @retval    pointer of build version 
 							 the verion is a string YYYYMMDD.XX where
							YYYYMMDD -  year/month/date
							XX -  serial number at same day 
 */
char *OHRL_GetOHRLIB_BUILDVERSION(void);
char *OHRL_GetOHRLIB_OHRLVERSION(void);
char *OHRL_GetOHRLIB_SPO2VERSION(void);
char *OHRL_GetOHRLIB_STEPVERSION(void);
char *OHRL_GetOHRLIB_SLEEPVERSION(void);

/**@brief ohr init 
 *
 * @details   do ohr initialize
 *
 * @note      call at ohr start 
 *             
 * @param[in]  block_id_encrypt     pointeer where to store encryption key
				       current               >0     startup current with auto gain control disabled
                                     bit0 to bit7 green current
                                     bit8 to bit15 ir current in case of spo2 enabled
                                     bit16 to bit23 r current in case of spo2 enabled		
                                    																 
																		 0        autocurrent	
						   max_current           0x30 to 0x3F  set max led current
							 config                0 daily heart rate
							                       1 excercise heart rate
																		 2 spo2
																		 3 daily spo2 and heart rate
																	   0xff     test ppg snr							
							 ohrlogbuff            pointer to a buff to logdata, the buff length should must be 32*20+1
 * @retval    OHRL_ENCRYPT_CHECK_FAIL   encryption verify fail    
 *            OHRL_ENCRYPT_CHECK_PASS   encryption verify pass 
 */
//unsigned char OHRL_init(uint32_t* block_id_encrypt);
unsigned char OHRL_init(uint32_t* block_id_encrypt,uint32_t current,uint8_t cfg, uint8_t *ohrlogbuff);


/*********************************************************************************************************************************
   OUTPUT of pedometer algorithm
*********************************************************************************************************************************/
typedef struct
{
  uint8_t instantsteps;  //immediate steps
	uint32_t TotalSteps_ul;  //total steps
	uint8_t  PedoSleep_flag;	// 0: active  1:Sleep
	uint8_t  PedoStatuschanged_flag;// 0: PedoSleep_flag not changed	1:PedoSleep_flag changed
																				// it is for monitor change of PedoSleep_flag.
  uint8_t   pace;                // pace in minute
	uint16_t  handdown_check_timer; //timer for display on at hand up , unit time is 1/SAMPLERATE_PEDO
	uint8_t   handup_Disp_flg;      //1 hand up, 2 hand down, app need reset to 0 once read it
	/* reference code for display on/off control by hand up detection
		if(PedoSummary.handup_Disp_flg==1) 
		{		
				PedoSummary.handdown_check_timer = SAMPLERATE_PEDO * 5; // max 5 seconds display on time
				PedoSummary.handup_Disp_flg = 0;
				display_on();
		}
		else if(PedoSummary.handup_Disp_flg==2)
		{
				PedoSummary.handup_Disp_flg = 0;
				display_off();
		}	
	*/
	
}type_PedoSummary; 
extern type_PedoSummary  PedoSummary;

/**@brief initialize step counter
 *
 * @details   initialize step counter, call at system startup
 *
 * @note      gsensor configure:  +-8G, 16bit, 25ODR
 *             
 * @param[in]  
							 dir_gsensor           set direction of x,y,z
							                       0:  z - point to watch face, x - point to finger
							                       1:  z - point to watch face, x - point to arm
																		 2:  z - point to watch face, y - point to finger
																		 3:  z - point to watch face, y - point to arm
																		 4:  z - point to watch bottom, x - point to finger
																		 5:  z - point to watch bottom, x - point to arm
																		 6:  z - point to watch bottom, y - point to finger
																		 7:  z - point to watch bottom, y - point to arm
 */
void  Initial_Pedometer(uint8_t dir_gsensor, uint8_t handup_enable);
//push acc data for step alorithem at OHR is not enabled.
void  OHRL_pushXYZ_4G(typ_fifodata * fifo); //push data when acc sense range is 4G low power mode;
void  OHRL_pushXYZ_8G(typ_fifodata * fifo); //push data when acc sense range is 8G normal mode;


#define SLEEP_STATUS_NOSLEEP   0  //not going to sleep
#define SLEEP_STATUS_DEEP   1     //deep sleep status
#define SLEEP_STATUS_LIGHT1 2     //light sleep level 1
#define SLEEP_STATUS_LIGHT2 3     //light sleep level 2
#define SLEEP_STATUS_WAKE		4     //awake segment during sleep 

#define SLEEP_STATUS_BUFF_LENGTH		30
typedef struct
{
	uint16_t  sleepduration;  //sleep time in minutes
	uint8_t   status[SLEEP_STATUS_BUFF_LENGTH];	//sleep status in recent 30 minutes
}type_sleepoutput; //

/**@brief SleepProcessMinute.
 *
 * @details    call at minute event
 * @param[in]  sleepout
 * @note       unless a sleep is end, the recent 30 minutes sleep status may be changed at process/
 * @retval     1  -  a complete sleep record is created
               0  -  sleep is on checking.
 */ 
uint8_t  SleepProcessMinute(type_sleepoutput * sleepout);

//reset sleep time
void Sleep_reset_sleeptime(void);

/**@brief get hrv rr.
 *
 * @details    get hrv rr, then clear existed rr data
 * @param[in]  adr  -- pointeer to store rr
 * @note       
 * @retval    total sets of rr 
 */ 
uint8_t  get_hrvRR(uint16_t *adr);

//logpedo>0 - >log step data
void  OHRL_logStep(uint8_t logpedo);
void  OHRL_reset(void);//call to force reset ohrl
//extern float rvalue2[10];

typedef struct {
	bool spo2_isrunning;    //true, spo2 is running, false spo2 is stopped
	uint8_t spo2_average;		// 6 point average spo2 value at 1 second interval, reset after no spo2 get for 10 seconds
	uint8_t measuretime;    // acummulated spo2 measure time, by second, max 255, reset at movement >0 
	uint8_t movement;       //movement or hand not at right posture       
  uint8_t pi_pure;	//10 set aveage pure pi of r, 100times enlarged, 
	            //0 - no regular pulse found
	            //<=8 signal is weak
	            //>15 signal is very good
} type_SPO2_output;


void get_spo2output(type_SPO2_output * spo2output);

bool OHRL_ppg_allowSuspend(void);
bool OHRL_ppg_allowResume(void);
uint8_t Sleep_getStatus(void);

/**@brief OHRL_getPPGmode
 *
 * @details    OHRL_getPPGmode
 * @param[in]  
 * @note       
 * @retval    0xff - wrist on/off check
*             0xfe   - snr test mode
 *            1    - sop2 mode
 *            0    - heart rate mode
 */ 
uint8_t OHRL_getPPGmode(void);

uint8_t OHRL_setDailySP2interval(uint16_t second); // 0 set success,1 set fail

// reset ohr algorithm
// normally , call this to restart ohrl algorithm after ohr off wrist for two minutes
void  OHRL_reset(void); 

//change heart rate daily / exercise mode  
// mode = 0 - exercise mode
// mode = 1 - daily mode
// any time call this change daily / exercise mode, dont need call ohrl_init again, also dont need call Si117x_Start again.
void  OHRL_setDailymode(uint8_t mode); 

#endif//_OHRL_H_
