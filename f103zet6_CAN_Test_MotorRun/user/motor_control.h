#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include"stdint.h"

#define P_MIN -12.5f
#define P_MAX 12.5f
#define V_MIN -30.0f
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 100.0f
#define T_MIN -18.0f
#define T_MAX 18.0f

int Motor_Reset(void);
int Motor_Foc_init(void);
int float_to_uint(float x, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int RUN_CIR_LOOP(int position,int velocity,int kp,int kd,int torque);
void CAN_SetTxPacket(void);


#endif
