#ifndef STEP_MOTOR_CONTROL
#define STEP_MOTOR_CONTROL

#include "stdint.h"

typedef struct
{
	uint8_t Motor_ID;
	uint8_t Motor_State;
	float Motor_Speed[10];
	float Motor_Pos[10];
}Step_Motor;


int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC);
int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC);
int Get_Real_Position(uint8_t ID);

int CAN_Test(void);

#endif
