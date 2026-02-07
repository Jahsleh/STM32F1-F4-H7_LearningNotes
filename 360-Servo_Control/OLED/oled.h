#ifndef __OLED_H
#define __OLED_H 

//#include "sys.h"

#include "stm32f1xx_hal.h"
#include "main.h"

#define u8 uint8_t
#define u16 uint16_t
#define u32 uint32_t

#define OLED_MODE 0
#define SIZE 16
#define XLevelL		0x00
#define XLevelH		0x10
#define Max_Column	128
#define Max_Row		64
#define	Brightness	0xFF 
#define X_WIDTH 	128
#define Y_WIDTH 	64	  

#define DC_GPIO_Pin GPIO_PIN_6
#define DC_GPIO_Port GPIOA
#define RES_GPIO_Pin GPIO_PIN_7
#define RES_GPIO_Port GPIOA
#define SCL_GPIO_Pin GPIO_PIN_15
#define SCL_GPIO_Port GPIOA
#define SDA_GPIO_Pin GPIO_PIN_3
#define SDA_GPIO_Port GPIOB 
#define OLED_CMD  0 //写命令
#define OLED_DATA 1 //写数据

#define OLED_SCL_Clr() HAL_GPIO_WritePin(GPIOA,SCL_GPIO_Pin,GPIO_PIN_RESET)//SCL
#define OLED_SCL_Set() HAL_GPIO_WritePin(GPIOA,SCL_GPIO_Pin,GPIO_PIN_SET)

#define OLED_SDA_Clr() HAL_GPIO_WritePin(GPIOB,SDA_GPIO_Pin,GPIO_PIN_RESET)//SDA
#define OLED_SDA_Set() HAL_GPIO_WritePin(GPIOB,SDA_GPIO_Pin,GPIO_PIN_SET)

#define OLED_RES_Clr() HAL_GPIO_WritePin(GPIOA,RES_GPIO_Pin,GPIO_PIN_RESET)//RES
#define OLED_RES_Set() HAL_GPIO_WritePin(GPIOA,RES_GPIO_Pin,GPIO_PIN_SET)

#define OLED_DC_Clr()  HAL_GPIO_WritePin(GPIOA,DC_GPIO_Pin,GPIO_PIN_RESET)//DC
#define OLED_DC_Set()  HAL_GPIO_WritePin(GPIOA,DC_GPIO_Pin,GPIO_PIN_SET)
//-----------------OLED端口定义---------------- 

//#define OLED_SCL_Clr() GPIO_ResetBits(GPIOA,SCK_Pin)//SCL
//#define OLED_SCL_Set() GPIO_SetBits(GPIOA,SCK_Pin)

//#define OLED_SDA_Clr() GPIO_ResetBits(GPIOB,MOSI_Pin)//SDA
//#define OLED_SDA_Set() GPIO_SetBits(GPIOB,MOSI_Pin)

//#define OLED_RES_Clr() GPIO_ResetBits(GPIOA,RES_Pin)//RES
//#define OLED_RES_Set() GPIO_SetBits(GPIOA,RES_Pin)

//#define OLED_DC_Clr()  GPIO_ResetBits(GPIOA,DC_Pin)//DC
//#define OLED_DC_Set()  GPIO_SetBits(GPIOA,DC_Pin)
 		     
void OLED_WR_Byte(unsigned char dat,unsigned char cmd);	    
void OLED_Display_On(void);
void OLED_Display_Off(void);	   							   		    
void OLED_Init(void);
void OLED_Clear(void);
void OLED_Clear_Part(void);
void OLED_DrawPoint(unsigned char x,unsigned char y,unsigned char t);
void OLED_Fill(unsigned char x1,unsigned char y1,unsigned char x2,unsigned char y2,unsigned char dot);
void OLED_ShowChar(unsigned char x,unsigned char y,unsigned char chr);
void OLED_ShowChar_Mini(u8 x,u8 y,u8 chr,u8 size1,u8 mode);
void OLED_ShowNum(unsigned char x,unsigned char y,unsigned long num,unsigned char len,unsigned char size);
//void OLED_ShowString(unsigned char x,unsigned char y, unsigned char *p);
void OLED_ShowString_Mini(uint8_t x,uint8_t y,uint8_t *chr,uint8_t size1,uint8_t mode);
void OLED_ShowString(unsigned char x,unsigned char y,unsigned char *chr);
void OLED_Set_Pos(unsigned char x, unsigned char y);
void OLED_ShowCHinese(unsigned char x,unsigned char y,unsigned char no);
void OLED_DrawBMP(unsigned char x0, unsigned char y0,unsigned char x1, unsigned char y1,unsigned char BMP[]);
void OLED_DrawPoint(u8 x,u8 y,u8 t);
void OLED_DrawLine(u16 x1, u16 y1, u16 x2, u16 y2);
void Draw_Plot(void);
void OLED_Refresh_Part(void);
void OLED_Refresh(void);
void OLED_Refresh_CLONE(void);
#endif

