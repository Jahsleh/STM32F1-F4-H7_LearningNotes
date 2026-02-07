#ifndef __SERVO_CONTROL_H
#define __SERVO_CONTROL_H

#include "stdint.h"

#define Yaw_Servo TIM_CHANNEL_3
#define Pitch_Servo TIM_CHANNEL_2
#define JiGuabfbi_Servo TIM_CHANNEL_1

#define JiGuabfbi_ON 500
#define JiGuabfbi_OFF 800

#define Servo_PWM_1du (2000/180.0)

/*	
	Q:过程噪声，Q增大，动态响应变快，收敛稳定性变坏
	R:测量噪声，R增大，动态响应变慢，收敛稳定性变好	
*/
#define KALMAN_Q        0.02
#define KALMAN_R        6.0000
/*           卡尔曼对三个轴加速度进行滤波处理           */

void Yaw_Servo_Control(int8_t Mic_Angle);
void Picture_HMI_Show(int8_t angle);
//double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);

#endif
