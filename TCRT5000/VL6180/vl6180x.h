#ifndef __VL6180X_H
#define __VL6180X_H
#include "myiic.h"
//#include "delay.h"
//#include "sys.h"

#define GPIO_0  PCout(13)  
#define GPIO_1  PBout(9) 

//void VL6180X_GPIO_Init(void);
void Data_write(uint8_t addrdata,uint8_t *data,uint8_t count);
uint8_t Data_read(uint8_t addrdata);
void WriteByte(uint16_t reg,uint8_t data);
uint8_t ReadByte(uint16_t reg);
uint8_t VL6180X_Init(void);
uint8_t VL6180X_Start_Range(void);
uint8_t VL6180X_Poll_Range(void);
uint8_t VL6180_Read_Range(void);
void VL6180X_Clear_Interrupt(void);



#endif
