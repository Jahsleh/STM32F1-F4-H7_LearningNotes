#include    "vl6180x.h"    
#include "stm32f1xx_hal.h"
#define addr_write 0x52
#define addr_read  0x53
/*
  初始化GPIO_0，GPIO_1端口
  并置输出为高电平
*/
//void VL6180X_GPIO_Init()
//{
//    GPIO_InitTypeDef  GPIO_InitStructure;
//	/*初始化GPIO1*/
//	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
//    GPIO_InitStructure.GPIO_Pin=GPIO_Pin_9;
//	GPIO_InitStructure.GPIO_Mode= GPIO_Mode_Out_PP;
//	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
//	GPIO_Init(GPIOB, &GPIO_InitStructure);
//	GPIO_SetBits(GPIOB,GPIO_Pin_9);
//	/*初始化GPIO0*/
//    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
//	GPIO_InitStructure.GPIO_Pin=GPIO_Pin_13;
//	GPIO_InitStructure.GPIO_Mode= GPIO_Mode_Out_PP;
//	GPIO_InitStructure.GPIO_Speed=GPIO_Speed_50MHz;
//    GPIO_Init(GPIOC, &GPIO_InitStructure);
//    GPIO_SetBits(GPIOC,GPIO_Pin_13);
//}


/*
   参数：addrdata是命令
         *data要发送的数据
		 count发送的字节个数
*/
 void Data_write(uint8_t addrdata,uint8_t *data,uint8_t count)
{
	uint8_t i=0;
	IIC_Start();
	IIC_Send_Byte(addrdata);
	IIC_Wait_Ack(); 
    for(i=0;i<count;i++)
    {			
	  IIC_Send_Byte(*(data+i));	
      IIC_Wait_Ack(); 	
    }	
    IIC_Stop();	
}

/*
   参数：addrdata 读命令
         返回的是字节数据
*/
uint8_t Data_read(uint8_t addrdata)
{
	uint8_t data=0;
	IIC_Start();
	IIC_Send_Byte(addrdata);//自己理解应该是0x53
	IIC_Wait_Ack(); 
	data=IIC_Read_Byte(0);
	IIC_Stop();	
    return data;
}

/*
   参数：reg 寄存器地址
         data 写入寄存器地址数据
*/
void WriteByte(uint16_t reg,uint8_t data)
{
   uint8_t data_write[3];
   data_write[0]=(reg>>8)&0xff;
   data_write[1]=reg&0xff;
   data_write[2]=data&0xff;
   Data_write(0x52,data_write,3);
}

/*
   参数：reg要读取寄存器地址

*/
  uint8_t ReadByte(uint16_t reg)
{
    uint8_t data_write[2];
	uint8_t receive_data=0;
	data_write[0]=(reg>>8)&0xff;
    data_write[1]=reg&0xff;
	Data_write(addr_write,data_write,2);
	receive_data=Data_read(addr_read);
	return receive_data;
}


/*
   VL6180X初始化
*/
  uint8_t VL6180X_Init()
  {
     uint8_t reset;
	  
//	 GPIO_0=0;
//     delay_ms(10);
//     GPIO_0=1;	
//     delay_ms(1);
	  
	 reset=ReadByte(0x016);//kanshifoufuwei
	 if(reset==1)
	 {
	   WriteByte(0X0207,0X01);
		 WriteByte(0X0208,0X01);
		 WriteByte(0X0096,0X00);
		 WriteByte(0X0097,0XFD);
		 WriteByte(0X00E3,0X00);
		 WriteByte(0X00E4,0X04);
		 WriteByte(0X00E5,0X02);
		 WriteByte(0X00E6,0X01);
		 WriteByte(0X00E7,0X03);
		 WriteByte(0X00F5,0X02);
		 WriteByte(0X00D9,0X05);
		 WriteByte(0X00DB,0XCE);
		 WriteByte(0X02DC,0X03);
		 WriteByte(0X00DD,0XF8);
		 WriteByte(0X009F,0X00);
		 WriteByte(0X00A3,0X3C);
		 WriteByte(0X00B7,0X00);
		 WriteByte(0X00BB,0X3C);
		 WriteByte(0X00B2,0X09);
		 WriteByte(0X00CA,0X09);
		 WriteByte(0X0198,0X01);
		 WriteByte(0X01B0,0X17);
		 WriteByte(0X01AD,0X00);
		 WriteByte(0X00FF,0X05);
		 WriteByte(0X0100,0X05);
		 WriteByte(0X0199,0X05);
		 WriteByte(0X01A6,0X1B);
		 WriteByte(0X01AC,0X3E);
		 WriteByte(0X01A7,0X1F);
		 WriteByte(0X0030,0X00);
		 
		 WriteByte(0X0011,0X10);
		 WriteByte(0X010A,0X30);
		 WriteByte(0X003F,0X46);
		 WriteByte(0X0031,0XFF);
		 WriteByte(0X0040,0X63);
		 WriteByte(0X002E,0X01);
		 WriteByte(0X001B,0X09);
		 WriteByte(0X003E,0X31);
		 WriteByte(0X0014,0X24);
		 
		 WriteByte(0x016,0x00);
	 }
     return 0;
  }
/*
    开始测量模式选择
    选择单次测量模式
*/
 uint8_t VL6180X_Start_Range()
  {
     WriteByte(0x018,0x01);
	 return 0;
  }
  
uint16_t timeoutcnt=0; 
/*poll for new sample ready */
uint8_t VL6180X_Poll_Range()
{
		uint16_t t=0;
    uint8_t status;
	  uint8_t range_status;
	  status=ReadByte(0x04f);
    range_status=status&0x07;
		while(range_status!=0x04)
		{
			  timeoutcnt++;
				if(timeoutcnt > 2)
				{
					break;
				}
				status=ReadByte(0x04f);
				range_status=status&0x07;
				delay_ms(1);
			
		}		  
		return 0;
}
   
  
  /*read range result (mm)*/
 uint8_t VL6180_Read_Range()
  {
    int range;
	range=ReadByte(0x062);
	return range;
  }
  
  /*clear interrupt*/
  void VL6180X_Clear_Interrupt()
  {
     WriteByte(0x015,0x07); 
  }
