#ifndef _MY_PID_H
#define _MY_PID_H

#include"gpio.h"
#include"tim.h"

extern float output1,output2;

float PID_realize(float actual_val,int target);
int myabs(int a);
void Set_Pwm_go(int moto1,int moto2);
void Set_Pwm_back(int moto1,int moto2);
int Incremental_PI (int Encoder,int Target);
float Xianfu_Pwm(float output);
float my_filter(int new_value);
int Vertical(float Med,float Angle);
int Velocity(int encoder_left,int encoder_right);

#endif
