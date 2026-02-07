#ifndef FILTER_H
#define FILTER_H

#include "stdint.h"

/************************ 滑动窗口滤波器 *****************************/
#define window_size 5            //滑动窗口长度


float sliding_average_filter(float value);

/*	
	Q:过程噪声，Q增大，动态响应变快，收敛稳定性变坏
	R:测量噪声，R增大，动态响应变慢，收敛稳定性变好	
*/
#define KALMAN_Q        0.02f
#define KALMAN_R        6.00f

float BaoLiu_SanWeiShu(float Num);
double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_y_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_z_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_Chassis_Speed_Vx(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_Chassis_Speed_Vy(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_Chassis_Speed_W(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_x_angle(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);
double KalmanFilter_y_angle(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R);

int32_t WitStartAccCali(void);
int32_t WitStopAccCali(void);

#endif
