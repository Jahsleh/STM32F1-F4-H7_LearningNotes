#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include"stdint.h"


int Motor_Reset(void);
int Motor_Foc_init(void);
int float_to_uint(float x, float x_min, float x_max, int bits);
float uint_to_float(int x_int, float x_min, float x_max, int bits);
int RUN_CIR_LOOP(int position,int velocity,int kp,int kd,int torque);
void CAN_SetTxPacket(void);

#endif
