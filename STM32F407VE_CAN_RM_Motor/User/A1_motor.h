#ifndef A1_MOTOR_H
#define A1_MOTOR_H

#include "stdint.h"
/*
电机控制命令数据包
*/
typedef struct
{
	uint8_t Start[2];
	uint8_t Motor_Id;
	uint8_t Reserved;
}HEAD;
typedef struct
{
	uint8_t Motor_mode;
	uint8_t Modify_bit;
	uint8_t Read_bit;
	uint8_t Reserved;
	
	uint32_t Modify;
	
	int16_t T;
	int16_t W;
	
	int32_t Pos;
	
	int16_t K_p;
	int16_t K_w;
	
	uint8_t low_HZ_index;
	uint8_t low_HZ_byte;
	
	uint32_t Res;
}Master_Tx;
typedef struct
{
	HEAD head_data;
	Master_Tx master_data;
}Motor_Data_Send;
typedef struct
{
	uint8_t Motor_mode;
	uint8_t Read_bit;
	uint8_t Temp;
	uint8_t Motor_error;
	
/*	uint32_t Read;	*/
	
	uint16_t T;
	uint16_t W;
	
	uint32_t LW;
	
/*	
	uint16_t W2;
	uint32_t LW2;	
*/
	
	uint16_t ACC;
/*	uint16_t Out_Acc;	*/
	
	uint32_t Pos;
/*	uint32_t Pos2;	*/
	
	uint16_t Gyro[3];
	uint16_t Acc[3];
/*	
预留位，暂时没有用，除非后期升级固件
	uint16_t Fgyro[3];
	uint16_t Facc[3];
	uint16_t Fmag[3];
	uint8_t Ftemp;
	uint16_t Force16;
	uint8_t Force8;
	uint8_t FError;
	uint8_t Res;
*/	
	uint32_t CRC_Data;
}Master_Rx;
typedef struct
{
	HEAD head_data;
	Master_Rx master_data;
}Motor_Data_Reserve;

void A1_motor_init_Mine(Motor_Data_Send* motor_s);
void A1_send_demo_Mine_Rihgt(Motor_Data_Send* motor_s);
void A1_send_demo_Mine_Left(Motor_Data_Send* motor_s);

#endif
