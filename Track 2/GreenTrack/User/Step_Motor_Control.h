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
	uint8_t Rx_Pack[6];
}Step_Motor;

typedef struct
{
	float Yaw,Pitc;
	int16_t Error_x,Error_y;
	float ZeroYaw,ZeroPitc;
}YunTai;

typedef struct
{
	float X,Y,Yaw_,S;
}Target;

typedef struct
{
	float Kp_pos,Kp_pos1,Kd_pos;
	float Kp_theta,Kp_theta2,Kd_theta;
	int32_t Vr,Vl,Acc;
	float M1,M2;
}PID_;

#define R_Wheel 0.0405f
#define L 0.175
#define Angle_2_Rad 0.01745f
#define Rad_2_Angle 57.29578f
#define Pi 3.141593f
double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_y_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC,uint8_t uart_choos);
int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC,uint8_t uart_choos);
int Get_Real_Position(uint8_t ID);
int Get_Pos_Instruction_Excution(void);
void ControlSpeed(uint8_t ID,float speed);
void Get_YunTai_Position(void);
void YunTai_Tracking_PID(Target* Pos_Pose,YunTai* Pos);
int32_t Minos_Pilos_SiShiWuRu(float* Flo);
void YunTai_Disable(void);
void YunTai_ReSet(void);
void YunTai_Enable(void);
void YunTai_Moshi1(void);
void YunTai_Moshi2(void);
void YunTai_Moshi3(void);
void YunTai_Moshi4(void);
void YunTai_Tracking_PID_Green(YunTai* Pos);
void YunTai_Tracking_PID_Green1(YunTai* Pos);
void NoiseLigth_Urgent_Off(void);
void NoiseLight_Urgent_Init(void);
void NoiseLight_Urgent_On(void);
#endif
