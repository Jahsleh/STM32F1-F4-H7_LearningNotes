#ifndef __SNAKE_GAIT_H
#define __SNAKE_GAIT_H

#define RADIAN 57.2957795
#define JOINT_MAX 17.5      //关节总长度（也可以说是等腰三角形边长）单位是厘米
#define JOINT_MIN 10       //关节最小长度
#define LATERAL_JOINT 7.5   //旁边关节长度
#define LATERAL_JOINT_ID 2  //旁边舵机ID

#define Joint_L 6.5    //单个关节长度  单位cm
/*
舵机ID，也可以说是舵机身份证，舵机和MCU通过ID来认出对方是谁
*/
#define SERVO1 1
#define SERVO2 2
#define SERVO3 3
#define SERVO4 4
#define SERVO5 5
#define SERVO6 6
#define SERVO7 7
#define SERVO8 8
#define SERVO9 9
#define SERVO10 10
#define SERVO11 11
#define SERVO12 12
#define SERVO13 13
#define SERVO14 14
#define SERVO15 15
#define SERVO16 16
#define SERVO17 17
#define SERVO18 18

/*
由于舵机质量不太好，舵机的机械中值误差非常的大，虽然可以调，但最多±6°
所以在计算的过程中要做处理，下面是各舵机的机械中值
*/
#define SERVO1_MEDIAN 0   //已调好
#define SERVO2_MEDIAN 0
#define SERVO3_MEDIAN 0
#define SERVO4_MEDIAN 0
#define SERVO5_MEDIAN 0
#define SERVO6_MEDIAN 0
#define SERVO7_MEDIAN 0
#define SERVO8_MEDIAN 0
#define SERVO9_MEDIAN 0
#define SERVO10_MEDIAN 0
#define SERVO11_MEDIAN 0
#define SERVO12_MEDIAN 0
#define SERVO13_MEDIAN 0
#define SERVO14_MEDIAN 0
#define SERVO15_MEDIAN 0
#define SERVO16_MEDIAN 0
#define SERVO17_MEDIAN 0
#define SERVO18_MEDIAN 0

#include"fashion_star_uart_servo.h"
#include"usart.h"

//和舵机通信的串口，这里是串口1
extern UART_HandleTypeDef* servoUsart; 
// 舵机控制相关的参数
// 时间间隔ms  
// 可以尝试修改设置更小的时间间隔，例如500ms
extern uint16_t interval; 
// 舵机执行功率 mV 默认为0	
extern uint16_t power;
// 设置舵机角度的时候, 是否为阻塞式 
// 0:不等待 1:等待舵机旋转到特定的位置; 
extern uint8_t wait; 
//如果想改变它们值的话去主函数


float Snake_Roll_Angle(float height);
void Snake_Roll_Left_1(float theory_angle);
void Snake_Roll_Right_1(float theory_angle);
void Snake_Peristalsis(float Step);
void Snake_Front(float Step);
void Snake_Roll_Right_2(float theory_angle);
void Snake_Roll_Left_2(float theory_angle);

void Snake_Front_Mine1(void);
void Snake_Front_Mine2(void);
void Snake_Front_Mine3(void);
void Snake_Front_Mine4(void);
void Snake_Front_Mine5(void);

void Snake_Zero(void);
void Snake_Front_Mine6(void);
void Snake_Front_Mine7(void);
void Snake_Front_Mine8(void);
void Snake_Front_Mine9(void);
void Snake_Front_Mine10(void);
void Snake_Front_Mine11(void);
	
#endif
