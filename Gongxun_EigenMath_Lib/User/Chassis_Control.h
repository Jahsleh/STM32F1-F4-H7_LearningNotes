#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "stdint.h"
#include "Matrix_hub.h"
#include "GetData.h"

#define R_Wheel 0.04f
#define a 0.109f
#define b 0.109f
#define FLOAT_TO_INT32(x) ((int32_t)(x)+0.5)>(x)?((int32_t)(x)):((int32_t)x+1)

typedef struct
{
	float X_Speed,Y_Speed,Omega;
}Fk_Speed;

typedef struct
{
	float X_,Y_,Rad;
}Fk_Odom;

typedef struct
{
	float X_Pos,X_Vel,Y_Pos,Y_Vel,Yaw,Yaw_Vel;
}Target;

typedef struct
{
	int32_t V1,V2,V3,V4;
}Input;

void Get_Chassis_FK_Speed(void);
void Get_Chassis_FK_Odom(void);
int32_t Minos_Pilos_SiShiWuRu(float* Flo);
Input* LQR_Controller(Kalman* X_Param,Kalman* Y_Param,Yaw_Param* Z_Param,Target* Param);

#endif
