
#include <stdio.h>
#include <stdint.h>
#include "types.h"
#include "twi_user.h"
#include "si117x_functions.h"
#include "si117x_config.h"
#include "icm426xx_user.h"
#ifdef OHRLIB_PRESENT	
#include "Ohrdriver.h"
#endif


#define SI117X_FIFO_LENGTH_HR   (SI117X_SAMPLERATE_HR*4/READREQUENCY)
#define SI117X_FIFO_LENGTH_IR   (SI117X_SAMPLERATE_WRISTOFF*2/READREQUENCY)
#define SI117X_FIFO_LENGTH_SPO2   (SI117X_SAMPLERATE_SPO2*8/READREQUENCY)

#define FREQ_SET_HR ((1000000/SI117X_SAMPLERATE_HR)/ 50)
#define FREQ_SET_IR ((1000000/SI117X_SAMPLERATE_WRISTOFF)/ 50)
//#define FREQ_SET_SPO2 ((1000000/SI117X_SAMPLERATE_SPO2)/ 50)
#define FREQ_SET_SPO2 ((1000000/64)/ 50)

#define RETVAL_CHECK(retv)   if (retval<0)return retval;  

static 	s16 lastfifocount = 0;	
static uint8_t si1181_rev;
//uint8_t Timer_vled_on = 0;

void setOhrcurrent_G(uint8_t value)
{
//	INFO_PRINTF(MOUDLE_NAME"sI1181 set green current = %02X",value);
	if(value==0)
	{
			Si117xParamSet(PARAM_PPG1_LED2_CONFIG, 0);
			Si117xParamSet(PARAM_PPG1_LED4_CONFIG, 0);		
	}
  else
	{
			Si117xParamSet(PARAM_PPG1_LED2_CONFIG, BIT6 + (value&0x3f));	
			Si117xParamSet(PARAM_PPG1_LED4_CONFIG, BIT6 + (value&0x3f));		
	}
}

void setOhrcurrent_SPO2(uint16_t value)
{
//	INFO_PRINTF(MOUDLE_NAME"sI1181 set spo2 current = %04X",value);
	if(value==0)
	{
			Si117xParamSet(PARAM_PPG3_LED1_CONFIG, 0);
			Si117xParamSet(PARAM_PPG2_LED3_CONFIG, 0);				
	}
  else
	{
			Si117xParamSet(PARAM_PPG2_LED1_CONFIG, BIT6 + ((value&0xff)&0x3f)); //ir
			Si117xParamSet(PARAM_PPG3_LED3_CONFIG, BIT6 + (((value>>8)&0xff)&0x3f));//r			
	}
}

int16_t Si117x_checkstart(void)
{
  uint8_t data1; 

	//INFO_PRINTF(MOUDLE_NAME"si1171 initialize!\r\n");

	data1= Si117xReadFromRegister(REG_PART_ID);

	if(data1 < 0x70 || data1 >0x85)return -99;	
		
	return 0 ;
}
/// start of si117x, 
///input : current , led current at start up
// return  0 - inital success
//         <0  - error
int16_t Si117x_Start(uint8_t mode,uint32_t current)
{

	int16_t  retval=0;
  uint8_t data1;
	
	data1= Si117xReadFromRegister(REG_PART_ID);
	
	//INFO_PRINTF(MOUDLE_NAME"sI1181 read id = %X\r\n", data1);
	
	if(data1 < 0x70 || data1 >0x85)return -99;	
	
	data1= Si117xReadFromRegister(REG_REV_ID);
  	
	if(data1>=2)
	{
		 si1181_rev = data1;
	}
	else return -98;	
		
	retval = Si117xSendCmd(1);//reset	
	RETVAL_CHECK(retval);
	
	nrf_delay_ms(10);
	
	Si117xWriteToRegister(REG_HW_KEY, 0x00); // Set HW_KEY to 0
	
	retval = Si117xReadFromRegister (REG_HW_KEY);
	
	if(retval!=0)return -2; // Read back HW_KEY to check	

	/*  PPG_MODE
	VDIODE  -   BIT7:BIT6  0:0.25V  1:0.35V 2:0.45V 3:0.55V
  EXT_PD  -   BIT5:BIT4  0:internal PD  1:EXT_PD1   2:EXT_PD2
  PD_CFG  -   BIT3:BIT0  BIT0:PD1  BIT1:PD2:  BIT2:PD3  BIT3:PD4	
	*/


	/*PPG_MEASCONFIG:   
	PPG_INTERRUPT_MODE  -  BIT5       0: wrsit on dectection, 1: wrist off detection
  PPG_RAW             -  BIT4       0: PPG pure             1: PPG raw
  ADC_AVG             -  BIT2:BIT0  ADC samples 1 - 1, 2 - 2, 3 - 4, 5 - 8
	*/

	/* PPG_ADCCONFIG
	DECIM      BIT7:BIT6, 0:64 1:128 2:256 3:512
	ADC_RANGE  BIT5:BIT4, 0:35
	CLK_DIV    BIT3:BIT0  0 TO 12 ,CLK_ADC = Fadc / power(2,CLK_DIV)
	*/


	switch(mode)
  {
		case 0://for hr
			//set Set 16Hz Measure Rate ((1000000/SI117X_SAMPLERATE)/ 50) = 1250 = 0X4E2
			Si117xParamSet(PARAM_TASK_ENABLE, BIT0+BIT1);
			Si117xParamSet(PARAM_MEASRATE_H, HIGH_BYTE(FREQ_SET_HR));
			Si117xParamSet(PARAM_MEASRATE_L, LOW_BYTE(FREQ_SET_HR));	
			Si117xParamSet(PARAM_PPG_MEASCOUNT, 0x01);
			Si117xParamSet(PARAM_PPG1_LED2_CONFIG, BIT6 + current&0xff);
			Si117xParamSet(PARAM_PPG1_LED4_CONFIG, BIT6 + (current&0x3f));
			Si117xParamSet(PARAM_PPG2_LED1_CONFIG, BIT6 + (current>>24)&0xff);//ir	
			
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_H, HIGH_BYTE(SI117X_FIFO_LENGTH_HR));	
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_L, LOW_BYTE(SI117X_FIFO_LENGTH_HR));
			Si117xParamSet(PARAM_PPG1_MODE, 0xF);		
			Si117xParamSet(PARAM_PPG2_MODE, 0xF);	
			Si117xParamSet(PARAM_PPG1_MEASCONFIG, 5);   //2 ADC SAMPLES	
			Si117xParamSet(PARAM_PPG2_MEASCONFIG, 5);   //2 ADC SAMPLES	
			Si117xParamSet(PARAM_PPG1_ADCCONFIG, BIT7+BIT5+BIT4);	
			Si117xParamSet(PARAM_PPG2_ADCCONFIG, BIT7+BIT5+BIT4);	
			Si117xParamSet(PARAM_MEAS_CNTL, 0); //2 bytes per PPG sample
			Si117xFlushFIFO();
			Si117xWriteToRegister (REG_IRQ_ENABLE, BIT0); // Enable FIFO interrupt
			break;
		case 0xFE:
			Si117xParamSet(PARAM_PPG1_LED3_CONFIG, BIT6 + (current&0x3f));
		case 1://for spo2
			Si117xParamSet(PARAM_TASK_ENABLE, BIT0+BIT1+BIT2+BIT3);	
			Si117xParamSet(PARAM_MEASRATE_H, HIGH_BYTE(FREQ_SET_SPO2));
			Si117xParamSet(PARAM_MEASRATE_L, LOW_BYTE(FREQ_SET_SPO2));	
			Si117xParamSet(PARAM_PPG_MEASCOUNT, 0x01);
			Si117xParamSet(PARAM_PPG1_LED2_CONFIG, BIT6 + (current&0xff)); //green	
			Si117xParamSet(PARAM_PPG1_LED4_CONFIG, BIT6 + (current&0xff)); //green	
			Si117xParamSet(PARAM_PPG2_LED1_CONFIG, BIT6 + (current>>8)&0xff);//ir				
			Si117xParamSet(PARAM_PPG3_LED3_CONFIG, BIT6 + (current>>16)&0xff);//r		
			Si117xParamSet(PARAM_PPG4_LED1_CONFIG, BIT6 + (current>>24)&0xff);//ir for wrist off
		
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_H, HIGH_BYTE(SI117X_FIFO_LENGTH_SPO2));	
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_L, LOW_BYTE(SI117X_FIFO_LENGTH_SPO2));		
			Si117xParamSet(PARAM_PPG1_MODE, 0xF);
			Si117xParamSet(PARAM_PPG2_MODE, 0x2);		
			Si117xParamSet(PARAM_PPG3_MODE, 0x2);		
			Si117xParamSet(PARAM_PPG4_MODE, 0xF);	
			Si117xParamSet(PARAM_PPG1_MEASCONFIG, 5);   //2 ADC SAMPLES 
			Si117xParamSet(PARAM_PPG2_MEASCONFIG, 5);   //2 ADC SAMPLES
			Si117xParamSet(PARAM_PPG3_MEASCONFIG, 5);   //2 ADC SAMPLES		
			Si117xParamSet(PARAM_PPG4_MEASCONFIG, 5);   //2 ADC SAMPLES		
			Si117xParamSet(PARAM_PPG1_ADCCONFIG, BIT7+BIT5+BIT4);
			Si117xParamSet(PARAM_PPG2_ADCCONFIG, BIT7+BIT5+BIT4);
			Si117xParamSet(PARAM_PPG3_ADCCONFIG, BIT7+BIT5+BIT4);	
			Si117xParamSet(PARAM_PPG4_ADCCONFIG, BIT7+BIT5+BIT4);
			Si117xParamSet(PARAM_MEAS_CNTL,2<<3); //2 bytes per PPG sample
			Si117xFlushFIFO();
			Si117xWriteToRegister (REG_IRQ_ENABLE, BIT0); // Enable FIFO interrupt
			break;
		case 0xff://ir only for wrist on detection
			Si117xParamSet(PARAM_TASK_ENABLE, BIT0);
			Si117xParamSet(PARAM_MEASRATE_H, HIGH_BYTE(FREQ_SET_IR));
			Si117xParamSet(PARAM_MEASRATE_L, LOW_BYTE(FREQ_SET_IR));	
			Si117xParamSet(PARAM_PPG_MEASCOUNT, 0x01);

			Si117xParamSet(PARAM_PPG1_LED1_CONFIG, BIT6 + (current>>24)&0xff);//ir	
		
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_H, HIGH_BYTE(SI117X_FIFO_LENGTH_IR));	
			Si117xParamSet(PARAM_FIFO_INT_LEVEL_L, LOW_BYTE(SI117X_FIFO_LENGTH_IR));	
				
			Si117xParamSet(PARAM_PPG1_MODE,0xF);		
			Si117xParamSet(PARAM_PPG1_MEASCONFIG, 5);   //2 ADC SAMPLES		
			Si117xParamSet(PARAM_PPG1_ADCCONFIG, BIT7+BIT5+BIT4);
		
			Si117xParamSet(PARAM_MEAS_CNTL, BIT6); //2 bytes per PPG sample
			Si117xFlushFIFO();
			Si117xWriteToRegister (REG_IRQ_ENABLE, BIT1); // Enable FIFO interrupt	
		break;
		default:
		break;
	}
		
	/*  MEAS_CONTL
	FIFO_TEST      BIT7   1 - FIFO test enabled
	FIFO_DISABLE   BIT6   1 - FIFO disabled
	PPG_SW_AVG     BIT5:BIT3  OSR = power(2,PPG_SW_AVG)
  ECG_SZ         BIT2   1 - 3bytes,  0 - 2 bytes
  PPG_SZ         BIT0   1 - 3bytes,  0 - 2 bytes		
	*/	
	

	
	
	/* REG_IRQ_ENABLE
	SAMPLE_INT_EN  BIT1
	FIFO_INT_EN    BIT0
	*/
	

	lastfifocount = 0;
	
  Si117xStart();
//	Timer_vled_on = 4;
	
//	INFO_PRINTF(MOUDLE_NAME"sI1181 start!\r\n");
	return retval;
}


//================================================================
s16  clear1171int()
{
	uint8_t retval = Si117xGetIrqStatus(si1181_rev);
	Si117xWriteToRegister(REG_HOSTIN0, retval);
	return Si117xSendCmd(0xD);	//clear interrupt	
}


void Si117x_Stop(void)
{
	clear1171int();
	Si117xStop();
}
//==================================================================
void Si117xReadFifo(typ_fifodata * fifo)
{
	int16_t bytesToRead = 0;
	int16_t fifocount = 0;	
	//clear1171int();
	
	fifocount = Si117xUpdateFifoCount(si1181_rev);

  bytesToRead = fifocount - lastfifocount; 
	if(bytesToRead<0)bytesToRead+=2048;
	
	lastfifocount = fifocount;
	
	if(bytesToRead==0)
	{
			fifo->datalen = 0;
			//OHR_LOG("Si117x bytesToRead is 0");
			return;
	}
	
	if(bytesToRead>256)
	{
		//OHR_LOG("Si117xFlushFIFO, data len = %d",bytesToRead);
		Si117xFlushFIFO();
		fifo->datalen = 0;
		
		return;
	}
	else
			Si117xBlockRead(REG_FIFO_READ, bytesToRead, fifo->data.bytes);	
	
	fifo->datalen = bytesToRead;
}

extern uint32_t counts_ppgint;
/**************************************************************************//**
 * @brief Main interrupt processing routine for Si117x.
 *****************************************************************************/
char spo2MeasureFlag = 0; //0£º¹Ø±ÕÑªÑõ¼à²â 1£º¿ªÆôÑªÑõ¼à²â
#define REPALY_IMU_LENGTH 42
//const short accXReplay[REPALY_IMU_LENGTH] = {232,132,182,203,253,212,248,189,200,216,163,198,196,217,168,212,219,221,174,207,225,233,241,240,228,207,235,203,221,234,237,223,216,233,220,203,226,243,221,234,204,250,273,232,197,267,294,346,285,233,323,217,291,260,245,423,310,308,305,294,300,301,307,286,301,310,286,314,295,310,293,305,303,310,285,316,291,301,302,303,302,302,298,312,300,301,307,297,306,308,300,309,301,300,306,303,306,307,300,309,306,302,305,308,292,319,317,292,299,267,315,287,305,304,301,296,292,310,270,300,317,291,298,284,309,277,278,301,297,260,317,300,315,228,336,278,302,277,299,299,308,300,298,294,335,294,315,304,296,283,306,313,323,301,266,313,307,321,293,302,304,293,299,301,302,305,312,295,302,310,299,294,305,313,306,295,309,299,297,310,305,300,299,312,303,307,296,322,296,311,307,317,298,303,311,306,288,312,327,296,312,300,300,313,310,297,308,307,320,295,305,306,302,322,309,310,315,302,323,294,312,314,310,326,312,308,305,314,306,301,313,311,308,308,311,305,321,296,317,304,303,316,315,312,304,306,314,307,318,315,297,319,304,312,305,309,307,312,306,309,307,308,316,320,303,294,312,314,295,326,287,317,301,297,301,303,310,300,304,318,286,316,333,316,308,308,302,310,310,301,307,301,312,304,303,305,315,305,316,310,312,307,300,314,301,316,307,307,305,302,309,305,305,311,300,309,304,309};
//const short accYReplay[REPALY_IMU_LENGTH] = {136,33,48,42,81,46,32,58,38,50,41,35,51,64,53,70,55,68,69,49,59,68,81,60,50,42,68,46,51,42,79,47,63,61,49,16,38,90,61,65,97,17,41,91,44,38,43,95,57,58,88,51,49,44,40,94,18,39,61,25,22,29,79,68,34,26,56,51,47,28,59,33,65,58,89,124,25,100,53,70,42,58,17,104,69,32,62,43,64,79,63,63,53,73,66,52,47,82,26,98,61,55,67,57,15,48,153,60,125,135,3,153,149,38,79,62,39,83,70,41,113,107,119,111,153,100,33,72,225,146,72,70,292,10,41,89,40,50,87,122,143,82,160,137,212,113,157,130,93,73,145,-2,11,135,262,188,198,231,162,143,202,151,208,216,185,258,203,259,239,184,225,204,232,260,227,262,224,215,251,276,246,257,276,282,248,291,297,257,272,254,252,271,315,266,278,287,296,320,211,334,282,250,296,297,263,316,290,298,298,227,268,225,255,279,239,212,207,195,163,225,323,232,286,246,246,252,253,291,287,262,265,229,261,290,232,293,288,303,285,250,295,278,291,253,280,281,250,312,230,228,247,258,235,251,252,221,270,269,281,256,265,244,273,307,233,194,262,263,280,247,243,277,290,250,262,287,262,280,267,236,292,401,339,309,304,251,257,292,261,303,313,295,323,254,294,281,291,294,280,323,276,315,295,291,279,316,279,295,284,301,284,290,265,305,251,282,274,279};
//const short accZReplay[REPALY_IMU_LENGTH] = {4225,4267,4263,4260,4245,4241,4222,4251,4252,4247,4250,4246,4244,4248,4258,4243,4248,4246,4257,4256,4251,4240,4241,4240,4257,4248,4239,4257,4244,4248,4248,4242,4258,4247,4241,4265,4250,4247,4257,4255,4251,4248,4248,4236,4249,4230,4220,4228,4255,4261,4220,4253,4243,4226,4214,4265,4266,4230,4246,4233,4238,4241,4239,4255,4246,4247,4245,4239,4245,4255,4253,4238,4252,4250,4236,4224,4262,4239,4239,4250,4244,4231,4250,4239,4242,4242,4252,4247,4248,4246,4242,4248,4256,4239,4250,4242,4241,4242,4239,4241,4248,4243,4244,4255,4248,4253,4269,4234,4267,4195,4255,4253,4239,4244,4245,4242,4258,4234,4261,4274,4238,4250,4243,4252,4223,4250,4261,4244,4242,4261,4236,4243,4203,4264,4241,4260,4229,4260,4243,4230,4239,4247,4259,4237,4231,4244,4239,4246,4242,4245,4248,4258,4239,4242,4216,4239,4235,4271,4234,4237,4248,4250,4239,4236,4249,4222,4241,4241,4242,4237,4239,4242,4242,4239,4235,4235,4239,4241,4214,4225,4260,4241,4233,4225,4240,4245,4228,4244,4231,4240,4235,4268,4238,4242,4213,4237,4242,4226,4241,4235,4232,4251,4235,4228,4239,4237,4230,4232,4251,4252,4222,4244,4227,4225,4245,4231,4241,4250,4245,4230,4247,4226,4216,4228,4249,4232,4234,4209,4253,4247,4236,4239,4226,4240,4255,4231,4249,4227,4231,4244,4227,4237,4231,4239,4242,4239,4242,4236,4236,4246,4242,4230,4245,4241,4238,4235,4233,4243,4233,4240,4240,4241,4235,4229,4242,4243,4236,4238,4241,4233,4243,4232,4230,4242,4238,4235,4240,4239,4240,4244,4269,4223,4217,4232,4231,4245,4244,4230,4237,4232,4229,4232,4221,4242,4246,4228,4237,4241,4239,4230,4241,4235,4237,4236,4245,4238,4246,4232,4237,4236,4239,4238,4237,4235,4242,4237,4235,4237};

const short accXReplay[REPALY_IMU_LENGTH] = {232,132,182,203,253,212,248,189,200,216,163,198,196,217,168,212,219,221,174,207,225,233,241,240,228,207,235,203,221,234,237,223,216,233,220,203,226,243,221,234,204,250};
const short accYReplay[REPALY_IMU_LENGTH] = {136,33,48,42,81,46,32,58,38,50,41,35,51,64,53,70,55,68,69,49,59,68,81,60,50,42,68,46,51,42,79,47,63,61,49,16,38,90,61,65,97,17}; 
const short accZReplay[REPALY_IMU_LENGTH] = {4225,4267,4263,4260,4245,4241,4222,4251,4252,4247,4250,4246,4244,4248,4258,4243,4248,4246,4257,4256,4251,4240,4241,4240,4257,4248,4239,4257,4244,4248,4248,4242,4258,4247,4241,4265,4250,4247,4257,4255,4251,4248}; 
void HeartRateMonitor_interrupt_handle(void)
{
	static s16 imu_acc[3] = {0,0,0};
	typ_fifodata si1171_fifodata;	
	typ_fifodata acc_fifodata = {0};

	dev_get_acc_gyro_fifo_data(); //²É¼¯IMUÊý¾Ý
	if(OHRL_getPPGmode()==0xff)
	{
		uint8_t fifodata[2];
		si1171_fifodata.data.bytes[1] = Si117xReadFromRegister(REG_HOSTOUT0);
		si1171_fifodata.data.bytes[0] = Si117xReadFromRegister(REG_HOSTOUT1);
		si1171_fifodata.datalen = 2;
	}
	else
		Si117xReadFifo(&si1171_fifodata);//read si117x data from fifo
	clear1171int();
	counts_ppgint += si1171_fifodata.datalen/4;
	////read acc data, 
	// NOTE: acc_fifodata.datalen SHOULD BE TOTAL BYTES OF DATA!!!!!! 
	u8 imuDataNumberHeart;
	imuDataNumberHeart = imuDataNumber>8?7:imuDataNumber;
	acc_fifodata.datalen = 6*imuDataNumberHeart;

	static u16 readIndex =0,spo2MeasureFlagSave =0;
	u8 magnetDataLength = 0,strble[200];
	if(spo2MeasureFlag != spo2MeasureFlagSave)
	{
		spo2MeasureFlagSave = spo2MeasureFlag;
		readIndex =0;
//		sprintf((char *)&strble, "spo2MeasureFlag:%d\r\n",spo2MeasureFlag);
//		ble_or_uart_printf(strble, strlen(strble));
	}
	if(spo2MeasureFlag)
	{
		for(u16 i = readIndex; i < (readIndex + imuDataNumberHeart);i++)
		{
			short  raw_acc_xyz[3];
			raw_acc_xyz[0] =accXReplay[i]; raw_acc_xyz[1] =accYReplay[i]; raw_acc_xyz[2] =accZReplay[i];
			memcpy(&acc_fifodata.data.bytes[(i-readIndex)*6], (u8 *)raw_acc_xyz , 6);
		}
		readIndex = (readIndex >= (REPALY_IMU_LENGTH-12))?0:(readIndex+imuDataNumberHeart);
	}
	else
	{
		for(u8 i=0; i < imuDataNumberHeart;i++)
		memcpy(&acc_fifodata.data.bytes[i*6], (u8 *)imu9AxisData[i].raw_acc_xyz , 6);
	}

	#ifdef OHRLIB_PRESENT	
	uint8_t ret = OHRL_IrqDatatProcess(&si1171_fifodata,&acc_fifodata);
//	for(u16 i=0; i < imuDataNumberHeart;i++)
//	{

//		magnetDataLength += sprintf((char *)&strble[magnetDataLength], "%d %d %d\r\n",
//	 								  acc_fifodata.data.words[i*3], acc_fifodata.data.words[i*3+1],  acc_fifodata.data.words[i*3+2]);
//	}
//	ble_or_uart_printf(strble, magnetDataLength);
	
	if(ret & 0x80)
	{
		 Si117x_Start(OHRL_getPPGmode(), OHRL_GetLEDcurrent_Total());		
	}
	else
	{
		if(ret & BIT0)
		{
			setOhrcurrent_G(OHRL_GetLEDcurrent_G());
		}	
		if(ret & BIT1)
		{
			setOhrcurrent_SPO2(OHRL_GetLEDcurrent_SPO2());
		}
	}
	OHRL_algorithm(secondOfDay);
	#endif			
}
