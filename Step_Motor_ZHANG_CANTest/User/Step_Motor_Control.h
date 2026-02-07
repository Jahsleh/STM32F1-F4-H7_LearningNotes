#ifndef STEP_MOTOR_CONTROL
#define STEP_MOTOR_CONTROL

#include "stdint.h"

#define FLOAT_TO_INT32(x) ((int32_t)(x)+0.5)>(x)?((int32_t)(x)):((int32_t)x+1)

typedef struct{
	float X_acc;
	float Y_acc;
	float Z_acc;
	float tem;
}Trans_Param;
typedef struct{
	float X_angle;
	float Y_angle;
	float Z_angle;
	float tem;
}Ang;
int Trans_All(Ang* Angle,Trans_Param* Vector,int Sequence);

typedef struct
{
	uint8_t Motor_ID;
	uint8_t Motor_State;
	float Motor_Speed[10];
	float Motor_Pos[10];
}Step_Motor;

typedef struct
{
	float X_,Y_,Omega_,Center;
	float Right,Left;
}Fk_;

typedef struct
{
	float X,Y,Yaw_,S;
}Target;

typedef struct
{
	float Kp,Ki,Kd;
	int32_t Vr,Vl,Acc;
}PID_;

#define R_Wheel 0.0415f
#define L 0.175
#define Angle_2_Rad 0.01745f
#define Rad_2_Angle 57.29578f
#define Pi 3.141593f

int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC);
int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC);
int Get_Real_Position(uint8_t ID);
void Get_Chassis_FK_Speed(void);
void Trajectory_Tracking_PID(Target* Pos_Pose,Fk_* Pos,float* yaw);
void Get_Chassis_FK_Odem(void);
void Trajectory_Tracking_PID_New(Target* Pos_Pose,Fk_* Pos,float* yaw);
void Trajectory_Tracking_PID_New_V1(Target* Pos_Pose,Fk_* Pos,float* yaw);
void Tim3_Motor_Control(void);
void Trajectory_Tracking_PID_DuoLun(Target* Pos_Pose,Fk_* Pos,float* yaw);
void Get_Chassis_FK_Odem_DuoLun(void);

int CAN_Test(void);

#endif
