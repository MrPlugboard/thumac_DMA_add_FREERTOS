#include "gd25qxx.h"
#include "spi.h"
#include "nrf_delay.h"
#include "exti.h"
#include "ble_nus.h"

#include "wdt.h"
static void GD25QXX_Write_NoCheck(u8* pBuffer,u32 WriteAddr,u16 NumByteToWrite,u32 cs_pin_number);
//////////////////////////////////////////////////////////////////////////////////	 
//本程序只供学习使用，未经作者许可，不得用于其它任何用途
//ALIENTEK STM32F429开发板
//GD25QXX驱动代码	   
//正点原子@ALIENTEK
//技术论坛:www.openedv.com
//创建日期:2016/1/16
//版本：V1.0
//版权所有，盗版必究。
//Copyright(C) 广州市星翼电子科技有限公司 2014-2024
//All rights reserved									  
////////////////////////////////////////////////////////////////////////////////// 	

u8 spi_readWriteByte(u8 headerBuffer, u32 cs_pin_number)
{
	u8 rxBuffer;
	nrf_spim1_transfer(cs_pin_number, &headerBuffer, 1, &rxBuffer, 0);
	
	return rxBuffer;
}

gd25qxx_write_addr_t gd25qxxWriteAddr={0};

void get_gd25qxx_zone_addr(u32 zoneStartAddr, u32 cs_pin_number)   
{
	u32 read_addr = zoneStartAddr;
	u8 readBuffer[8] = {0};
	u32 read_addr_max = read_addr + 0x1000*48*2; //96个扇区
	if(read_addr_max > GD25QX_MAX_ADDR)
		read_addr_max = GD25QX_MAX_ADDR +1;
	while(1)
	{
		if(read_addr >= (read_addr_max)) //循环回去
			break;
		GD25QXX_Read(readBuffer,read_addr,8,cs_pin_number); //从最新的数据开始读NumByteToRead个
		
		if(gd25qxxe_is_FF(readBuffer, 8) ) //全为0xFF，代表找到了写入的起始地址。
		{
			if(zoneStartAddr == GD25QX_HEART_RATE_PRESSURE_ADDR)
				gd25qxxWriteAddr.heartRate_air_write_addr = read_addr;
			else
				gd25qxxWriteAddr.stepCount_write_addr = read_addr;
			break;
		}
		read_addr = read_addr + 8;
	}
}
void GD25QXX_Init(void)
{ 
	heartRate_Pressure_t heartRatePressure[5] = {0};
	heartRate_Pressure_t heartRatePressureRead[5] = {0};

	judge_external_flash_status(FLASH_SS_PIN);
	judge_external_flash_status(FLASH_SS1_PIN);
	judge_external_flash_status(FLASH_SS2_PIN);
	if(tag_status.EXTERNAL_FLASH_0)
		printf("EXTERNAL_FLASH_0 OK\r\n");
	else
		printf("EXTERNAL_FLASH_0 ERROR\r\n");
	
	if(tag_status.EXTERNAL_FLASH_1)
	{
		u8 readBuffer[12];
		printf("EXTERNAL_FLASH_1 OK\r\n");
	
	}
	else
		printf("EXTERNAL_FLASH_1 ERROR\r\n");
	if(tag_status.EXTERNAL_FLASH_2)
		printf("EXTERNAL_FLASH_2 OK\r\n");
	else
		printf("EXTERNAL_FLASH_2 ERROR\r\n");

	
}



//读取GD25QXX的状态寄存器，GD25QXX一共有3个状态寄存器
//状态寄存器1：
//BIT7  6   5   4   3   2   1   0
//SPR   RV  TB BP2 BP1 BP0 WEL BUSY
//SPR:默认0,状态寄存器保护位,配合WP使用
//TB,BP2,BP1,BP0:FLASH区域写保护设置
//WEL:写使能锁定
//BUSY:忙标记位(1,忙;0,空闲)
//默认:0x00
//状态寄存器2：
//BIT7  6   5   4   3   2   1   0
//SUS   CMP LB3 LB2 LB1 (R) QE  SRP1
//状态寄存器3：
//BIT7      6    5    4   3   2   1   0
//HOLD/RST  DRV1 DRV0 (R) (R) WPS ADP ADS
//regno:状态寄存器号，范:1~3
//返回值:状态寄存器值
u8 GD25QXX_ReadSR(u8 regno, u32 cs_pin_number)   
{  
	u8 byte=0,command=0; 
    switch(regno)
    {
        case 1:
            command=CMD_Read_Status_Register_1;    //读状态寄存器1指令
            break;
        case 2:
            command=CMD_Read_Status_Register_2;    //读状态寄存器2指令
            break;
        default:
            command=CMD_Read_Status_Register_1;    
            break;
    }

	u8 headerBuffer[20];
	headerBuffer[0] = command;
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 1, &byte, 1);	
	
	return byte;   
} 
//写GD25QXX状态寄存器
void GD25QXX_Write_SR(u8 regno,u8 sr, u32 cs_pin_number)
{   
    u8 command=0;
    switch(regno)
    {
        case 1:
            command=CMD_Write_Status_Register_1;    //写状态寄存器1指令
            break;
        case 2:
            command=CMD_Write_Status_Register_2;    //写状态寄存器2指令
            break;
        default:
            command=CMD_Write_Status_Register_3;    
            break;
    } 
	u8 headerBuffer[20];
	headerBuffer[0] = command;
	headerBuffer[1] = sr;
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 1+1, NULL, 0);
 	      
}   
//GD25QXX写使能	
//将WEL置位   
void GD25QXX_Write_Enable(u32 cs_pin_number)
{
    spi_readWriteByte(CMD_Write_Enable, cs_pin_number);   //发送写使能  
   	      
} 
//GD25QXX写禁止	
//将WEL清零  
void GD25QXX_Write_Disable(u32 cs_pin_number)  
{    
    spi_readWriteByte(CMD_Write_Disable, cs_pin_number);  //发送写禁止指令    
} 

//读取芯片ID
//返回值如下:				   

u16 GD25QXX_ReadID(u32 cs_pin_number)
{
	u16 Temp = 0;
	u8 headerBuffer[20] = {0},rxBuffer[20] = {0};
	headerBuffer[0] = CMD_Manufacturer_Device_ID;
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 4, rxBuffer, 2);		 			   
	Temp|=rxBuffer[0]<<8;  
	Temp|=rxBuffer[1];	 

	return Temp;
}   		    
//读取SPI FLASH  
//在指定地址开始读取指定长度的数据
//pBuffer:数据存储区
//ReadAddr:开始读取的地址(24bit)
//NumByteToRead:要读取的字节数(最大65535)
void GD25QXX_Read(u8* pBuffer,u32 ReadAddr,u16 NumByteToRead,u32 cs_pin_number) 
{ 
	u8 headerBuffer[20] = {0},rxBuffer[20] = {0};
	headerBuffer[0] = CMD_Read_Data;
	headerBuffer[1] = (u8)((ReadAddr)>>16);
	headerBuffer[2] = (u8)((ReadAddr)>>8);   
	headerBuffer[3] = (u8)ReadAddr;
	//每次最多读4096个字节
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 4, pBuffer, NumByteToRead);	
}



//从小到大顺序读取
/*
	readStatus：读取状态 0：从头开始读，1：每8个字节为单位顺序往前读。
*/
u8 GD25QXX_Order_Read_8byte(u8* pBuffer, u32 readStartAddr, u8 readStatus,u32 cs_pin_number)
{
	u8  write_addr_buff[4];
	u32 secpos;
	static u32 read_addr =0;
	u32 read_addr_max = readStartAddr + 0x1000*48*2; //48*2个扇区
	if(read_addr_max > GD25QX_MAX_ADDR)
		read_addr_max = GD25QX_MAX_ADDR +1;
	
	if(read_addr >= (read_addr_max)) //到头了
		return 0;
	if(readStatus == 0)
	{
		read_addr = readStartAddr;
	}
	
	GD25QXX_Read(pBuffer,read_addr,8,cs_pin_number); //从最新的数据开始读NumByteToRead个
	
	if(gd25qxxe_is_FF(pBuffer, 8)) //如果为0xff就跳转读下一个扇区
	{
		secpos=read_addr/4096 + 1;//跳转下一个扇区地址
		if(secpos >= 128)
			return 0;
		read_addr = secpos*4096; 
		GD25QXX_Read(pBuffer,read_addr,8,cs_pin_number); //再次从这个扇区地址开始读
		
		if(gd25qxxe_is_FF(pBuffer, 8)) //如果还是为0xff就说明真没有数据了
			return 0;
	}
	else
		read_addr = read_addr + 8;
	
	return 1;
}

//判断buffer是否全为0xff
u8 gd25qxxe_is_FF(u8 * buffer, u16 length)
{
	u8 i;
	for(i = 0; i < length; i++)
	{
		if(buffer[i] != 0xff)break;
	}
	if(i==length) //全为0xFF
	{
		return 1;
	}
	return 0;
}
//SPI在一页(0~65535)内写入少于256个字节的数据
//在指定地址开始写入最大256字节的数据
//pBuffer:数据存储区
//WriteAddr:开始写入的地址(24bit)
//NumByteToWrite:要写入的字节数(最大256),该数不应该超过该页的剩余字节数!!!	 
void GD25QXX_Write_Page(u8* pBuffer,u32 WriteAddr,u16 NumByteToWrite, u32 cs_pin_number)
{
	u16 i;  
	GD25QXX_Write_Enable(cs_pin_number);                  //SET WEL

	u8 headerBuffer[266] = {0},rxBuffer[20] = {0};
	headerBuffer[0] = CMD_Page_Program;
	headerBuffer[1] = (u8)((WriteAddr)>>16);
	headerBuffer[2] = (u8)((WriteAddr)>>8);   
	headerBuffer[3] = (u8)WriteAddr;
	memcpy(&headerBuffer[4], pBuffer, NumByteToWrite);
	
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 4+NumByteToWrite, rxBuffer, 0);		 			   
    
	GD25QXX_Wait_Busy(cs_pin_number,100);	//等待写入结束
} 
//无检验写SPI FLASH 
//必须确保所写的地址范围内的数据全部为0XFF,否则在非0XFF处写入的数据将失败!
//具有自动换页功能 
//在指定地址开始写入指定长度的数据,但是要确保地址不越界!
//pBuffer:数据存储区
//WriteAddr:开始写入的地址(24bit)
//NumByteToWrite:要写入的字节数(最大65535)
//CHECK OK
void GD25QXX_Write_NoCheck(u8* pBuffer,u32 WriteAddr,u16 NumByteToWrite, u32 cs_pin_number)   
{ 			 		 
	u16 pageremain;	   
	pageremain=256-WriteAddr%256; //单页剩余的字节数		 	    
	if(NumByteToWrite<=pageremain)pageremain=NumByteToWrite;//不大于256个字节
	while(1)
	{
		GD25QXX_Write_Page(pBuffer,WriteAddr,pageremain,cs_pin_number);
		if(NumByteToWrite==pageremain)break;//写入结束了
	 	else //NumByteToWrite>pageremain
		{
			pBuffer+=pageremain;
			WriteAddr+=pageremain;	

			NumByteToWrite-=pageremain;			  //减去已经写入了的字节数
			if(NumByteToWrite>256)pageremain=256; //一次可以写入256个字节
			else pageremain=NumByteToWrite; 	  //不够256个字节了
		}
	};	    
} 
//写SPI FLASH  
//在指定地址开始写入指定长度的数据
//该函数带擦除操作!
//pBuffer:数据存储区
//WriteAddr:开始写入的地址(24bit)						
//NumByteToWrite:要写入的字节数(最大65535)   

void GD25QXX_Write(u8* pBuffer,u32 WriteAddr,u16 NumByteToWrite, u32 cs_pin_number)
{
	u32 secpos;
	u8 GD25QXX_BUFFER[4096];
	u16 secoff;
	u16 secremain;	   
 	u16 i;
	u8 * GD25QXX_BUF;

  GD25QXX_BUF = GD25QXX_BUFFER;	     
 	secpos=WriteAddr/4096;//扇区地址  
	secoff=WriteAddr%4096;//在扇区内的偏移
	secremain=4096-secoff;//扇区剩余空间大小 
 	if(NumByteToWrite <= secremain)secremain = NumByteToWrite;//不大于4096个字节
	while(1) 
	{
		GD25QXX_Read(GD25QXX_BUF,secpos*4096,4096,cs_pin_number);//读出整个扇区的内容
		for(i=0;i<secremain;i++)//校验数据
		{
			if(GD25QXX_BUF[secoff+i]!=0XFF)break;//需要擦除  	  
		}
		if(i<secremain)//需要擦除
		{
			GD25QXX_Erase_Sector(secpos,cs_pin_number);//擦除这个扇区
			for(i=0;i<secremain;i++)	   //复制
			{
				GD25QXX_BUF[i+secoff]=pBuffer[i];
			}
			for(i=0;i<(4096-secremain-secoff);i++)  //将一个扇区内旧数据填充为0xff
			{
				GD25QXX_BUF[i+secoff+secremain]=0xFF;
			}
			GD25QXX_Write_NoCheck(GD25QXX_BUF,secpos*4096,4096,cs_pin_number);//写入整个扇区  
		}else 
		{
		 GD25QXX_Write_NoCheck(pBuffer,WriteAddr,secremain,cs_pin_number);//写已经擦除了的,直接写入扇区剩余区间. 		
		}

		if(NumByteToWrite==secremain)break;//写入结束了
		else//写入未结束
		{
			secpos++;//扇区地址增1
			secoff=0;//偏移位置为0 	 
			pBuffer+=secremain;  //指针偏移
			WriteAddr+=secremain;//写地址偏移	   
			NumByteToWrite-=secremain;				//字节数递减
			if(NumByteToWrite>4096)secremain=4096;	//下一个扇区还是写不完
			else secremain=NumByteToWrite;			//下一个扇区可以写完了
		}
	};
}


void judge_external_flash_status(u32 csPinNumber)
{	
	u16 GD25QXX_TYPE,flashStatus;
	nrf_delay_ms(5);
	GD25QXX_TYPE = GD25QXX_ReadID(csPinNumber);	        //读取FLASH ID.
	if(GD25QXX_TYPE==0xC815 || GD25QXX_TYPE==0xC817)
		flashStatus = 1;
	else
		flashStatus = 0;
	
	if(csPinNumber == FLASH_SS_PIN)
		tag_status.EXTERNAL_FLASH_0  = flashStatus;
	else if(csPinNumber == FLASH_SS1_PIN)
		tag_status.EXTERNAL_FLASH_1  = flashStatus;
	else if(csPinNumber == FLASH_SS2_PIN)
		tag_status.EXTERNAL_FLASH_2  = flashStatus;
	
}



//擦除整个芯片		  
//等待时间超长...
void GD25QXX_Erase_Chip(u32 cs_pin_number) 
{                                   
    GD25QXX_Write_Enable(cs_pin_number);                  //SET WEL 
    GD25QXX_Wait_Busy(cs_pin_number,60000);    //等待芯片擦除结束,最长可能需要1分钟

    spi_readWriteByte(CMD_Chip_Erase,cs_pin_number);        //发送片擦除命令  
  	
	GD25QXX_Wait_Busy(cs_pin_number,60000);   	//等待芯片擦除结束,最长可能需要1分钟
}   
//擦除一个扇区
//Dst_Addr:扇区地址 根据实际容量设置
//擦除一个扇区的最少时间:150ms
void GD25QXX_Erase_Sector(u32 Dst_Addr,u32 cs_pin_number)
{  
	u8 pBuffer[20];
 	Dst_Addr*=4096;
    GD25QXX_Write_Enable(cs_pin_number);                  //SET WEL 	 
    GD25QXX_Wait_Busy(cs_pin_number,200);   
	
	u8 headerBuffer[20] = {0},rxBuffer[20] = {0};
	headerBuffer[0] = CMD_Sector_Erase;
	headerBuffer[1] = (u8)((Dst_Addr)>>16);
	headerBuffer[2] = (u8)((Dst_Addr)>>8);   
	headerBuffer[3] = (u8)Dst_Addr;	
	nrf_spim1_transfer(cs_pin_number, headerBuffer, 4, pBuffer, 0);		
	 	      
    GD25QXX_Wait_Busy(cs_pin_number,200);   				    //等待擦除完成
}  
//等待空闲
//u16 maxDelayTime = 0;
void GD25QXX_Wait_Busy(u32 cs_pin_number, u16 waitTimeOut) 
{   
	#define DIVIDEND_S 4
	u32 delayMsCNT = 0;
	//如果这个flash本身就有问题，就不等待
	if(!tag_status.EXTERNAL_FLASH_0 && cs_pin_number == FLASH_SS_PIN )
		return ;
	else if(!tag_status.EXTERNAL_FLASH_1 && cs_pin_number == FLASH_SS1_PIN)
		return ;
	else if(!tag_status.EXTERNAL_FLASH_2 && cs_pin_number == FLASH_SS2_PIN)
		return ;
	/////////////////
	while((GD25QXX_ReadSR(1,cs_pin_number)&0x01)==0x01 && (delayMsCNT/DIVIDEND_S) < waitTimeOut) // 等待BUSY位清空，最长等待时间3s
	{
		nrf_delay_us(250);
		feed_wdt_user();
		delayMsCNT ++ ;
	}
//	if(maxDelayTime < (delayMsCNT/DIVIDEND_S))
//		maxDelayTime = (delayMsCNT/DIVIDEND_S);
	if((delayMsCNT/DIVIDEND_S) >= waitTimeOut) //超过了等待时间，就读取一下deviceID，
	{
		judge_external_flash_status(cs_pin_number); //确认下外部flash状态
	}
}
//进入掉电模式
void GD25QXX_PowerDown(u32 cs_pin_number) 
{ 
    spi_readWriteByte(CMD_Deep_Power_Down,cs_pin_number);     //发送掉电命令       
    nrf_delay_us(3);                            //等待TPD  
}   
//唤醒
void GD25QXX_WAKEUP(u32 cs_pin_number) 
{  
    spi_readWriteByte(CMD_Release_From_Deep_Power_Down,cs_pin_number);  //  send GD25QX_PowerDown command 0xAB    
  	
    nrf_delay_us(3);                                //等待TRES1
}   
