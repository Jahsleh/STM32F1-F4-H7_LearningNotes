#ifndef ROBOT_ARM_CONTROL_H
#define ROBOT_ARM_CONTROL_H

#include "stdint.h"

#define Angle_2_Rad 0.01745f
#define Rad_2_Angle 57.29578f
#define Pi 3.141593f
#define L2 12.0f  //单位为厘米cm
#define L3 12.0f
#define Alpha2 1.57f  //90°
#define Alpha3 0.295969f //16.9577633°
#define FLOAT_TO_INT32(x) ((int32_t)(x)+0.5)>(x)?((int32_t)(x)):((int32_t)x+1)

typedef struct
{
	int32_t J_Motor[3];
	float Target_Pos[3];
}ARM_Joint;

int Robot_Arm_ik(ARM_Joint* Target_Position);
void Get_Robotic_ARM_Pos(void);
int Get_TargetPos_Cordinat(void);

#endif
