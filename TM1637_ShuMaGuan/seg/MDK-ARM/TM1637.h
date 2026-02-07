#ifndef __TM1637_H
#define __TM1637_H	

/*
欢迎关注公众号：嵌入式从0到1

公众号内容面向大学生，电子爱好者，玩模块，学硬件，带领大家从0走到1，
每个月会做一个毕业设计难度的DIY内容，下学期大四的朋友可以关注一下，
到时做毕设就不用找人啦，欢迎学弟学妹来关注哈。
*/

//------------------------------------------------------------移植修改区-----------------------------------------------------------------------
//TM1637硬件接口定义
#include "main.h"

//引脚的时钟使能函数的宏定义
#define TM1637_RCC_Cmd    RCC_APB2PeriphClockCmd
//DIO和CLK相关引脚的宏定义，用户只需要修改相关宏即可

//时钟线和数据线高低电平的宏定义，不需修改
#define      CLK_1         HAL_GPIO_WritePin(CLK_GPIO_Port,CLK_Pin,GPIO_PIN_SET)
#define      CLK_0         HAL_GPIO_WritePin(CLK_GPIO_Port,CLK_Pin,GPIO_PIN_RESET)
#define      DIO_1         HAL_GPIO_WritePin(DIO_GPIO_Port,DIO_Pin,GPIO_PIN_SET)
#define      DIO_0         HAL_GPIO_WritePin(DIO_GPIO_Port,DIO_Pin,GPIO_PIN_RESET)
#define      DIOr					 HAL_GPIO_ReadPin(DIO_GPIO_Port,DIO_Pin)

//相关函数声明  
void GPIO_Config(void);

void TM1637_WriteBit(unsigned char mBit);
void TM1637_WriteByte(unsigned char Byte);


//IIC开始
void TM1637_start(void);

//IIC应答
void TM1637_ack(void);
void delay_us(int i);
//IIC停止
void TM1637_stop(void);
	
//写数据函数
void TM1637_Write(unsigned char DATA);

//按顺序显示
void TM1637_display(uint8_t a,uint8_t b,uint8_t c,uint8_t d,uint8_t h);

 
#endif 
