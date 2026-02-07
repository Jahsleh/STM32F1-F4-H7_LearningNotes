#ifndef _IIC_H
#define _IIC_H
#include "stm32f1xx_hal.h"

#define  u8 unsigned char 
#define  u16 unsigned short
	
#define SCL_H         HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
#define SCL_L         HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
   
#define SDA_H         HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);
#define SDA_L         HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);

#define SCL_read      HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_6)
#define SDA_read      HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_7)
void I2C_GPIO_Config(void);
void I2C_Stop(void);
u8 Single_WriteI2C_byte(u8 Slave_Address,u8 REG_Address,u8 data);
u8 Single_ReadI2C(u8 Slave_Address,u8 REG_Address,u8 *REG_data,u8 length);
u8 takeRangeReading(u8 Slave_Address);
u8 requestRange(u8 Slave_Address,uint16_t *distance);
u8 changeAddress(u8 oldAddress, u8 newAddress);
u8 find_addr(u8 add);
#endif
