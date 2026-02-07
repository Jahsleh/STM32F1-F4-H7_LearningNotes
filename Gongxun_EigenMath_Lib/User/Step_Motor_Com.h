#ifndef STEP_MOTOR_COM_H
#define STEP_MOTOR_COM_H

#include "stdint.h"

typedef struct
{
	uint8_t Motor_ID;
	uint8_t CMD_ID;
	uint8_t Motor_Speed;
	uint8_t Check_Num;
}Step_Motor_Speed;

typedef struct
{
	uint8_t Motor_ID;
	uint8_t CMD_ID;
	uint8_t Motor_Speed;
	uint32_t Motor_Pos;
	uint8_t Check_Num;	
}Step_Motor_Pos;

typedef struct
{
	uint8_t Motor_ID;
	uint8_t CMD_ID;
	int32_t Real_Pos;
	uint8_t Check_Num;
	float Motor_Pos[8];
}Step_Motor_Pos_RX;

typedef struct
{
	uint8_t Speed_State[3];
	uint8_t Pos_State[3];
	uint8_t Encoder[6];
}Step_Motor_Rx;

int Step_Motor_Speed_Control(uint8_t motor_id,int motor_speed);
int Step_Motor_Pos_Control(uint8_t motor_id,int motor_speed,float motor_pos);
int Step_Motor_Resive_Real_Pos(uint8_t motor_id);
//int Get_Pos_Instruction_Excution(uint8_t motor_id,uint8_t cmd_id);

#endif
