#ifndef __US_H
#define __US_H

#include "stdint.h"

typedef union
{
	float Lider_Data;
	uint32_t lider_data_z;
}lider;

typedef struct 
{
	int8_t Real_Angle;
	int16_t Angle_sum;
	int8_t Micro_Angle;
	uint8_t Usart1_Rx[3];
}Microphon_Data;

typedef struct
{
	uint8_t buffer[20];
	uint8_t Angle;
}Usart2_RX;

void laser1_get(void );
void data_handle(void );
extern int i;
 
#endif

