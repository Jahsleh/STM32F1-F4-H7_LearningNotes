#ifndef A1_MOTOR_H
#define A1_MOTOR_H

#include "stdint.h"
/*
电机控制命令数据包
*/
typedef struct
{
	uint8_t start[2];
	uint8_t motor_Id;
	uint8_t reserved;
}HEAD;
typedef struct
{
	uint8_t motor_mode;
	uint8_t modify_bit;
	uint8_t read_bit;
	uint8_t reserved;
	
	uint32_t modify;
	
	int16_t T;
	int16_t W;
	
	int32_t Pos;
	
	int16_t K_p;
	int16_t K_w;
	
	uint8_t low_HZ_index;
	uint8_t low_HZ_byte;
	
	uint32_t Res;
}Masetr;
typedef struct
{
	HEAD head_data;
	Masetr master_data;
}Motor_Data_Send;
extern Motor_Data_Send A1_Motor;
void A1_motor_init_Mine(Motor_Data_Send* motor_s);
void A1_send_demo_Mine(Motor_Data_Send* motor_s);

#endif
