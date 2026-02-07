#include "Task_Planning.h"
#include "gpio.h"
#include "Step_Motor_Control.h"
#include "GetData.h"
#include "stdio.h"
#include "main.h"
#include "usart.h"

float Task_xx[18] = {1.53,0,1.2,0,-1.2,0,0.9,0,0.9,0,0.61,0,-0.61,0,0.31,0,0.31},Task_yy[18] = {0,90,0,-90,0,-90,0,90,0,90,0,-90,0,-90,0,90,0};
//float Task_xx[18] = {1.55,0,1.22,0,-1.22,0,0.91,0,0.91,0,0.61,0,-0.61,0,0.31,0,0.31},Task_yy[18] = {0,90,0,-90,0,-90,0,90,0,90,0,-90,0,-90,0,90,0};
float Task_xx1[6] = {1.53,0,1.2,0,-0.3},Task_yy1[6] = {0,90,0,-90,0};
float Task_xx_back[18],Task_yy_back[18];
float Task_xx_back1[6],Task_yy_back1[6];
int Task_cnt = 0,Task_cnt_back;
int Task_cnt1 = 0,Task_cnt_back1;

extern struct Ang angle;
extern Fk_  Chassis_Odem;
extern Fk_  Chassis_Speed;
extern Target Position;;
extern Step_Motor Tx_Pack_Can;
extern int velmax;

void Send_Task(uint8_t Num)
{
	uint8_t Buff[3] = {0x0a,0,0x0b};
	Buff[1] = Num;
	HAL_UART_Transmit(&huart3,Buff,3,1);
}

void Task_init(void)
{
	Position.S = Task_xx[0];
	Position.X = 0;
	Position.Y = 0;
	Position.Yaw_ = 0;	
	Task_xx_back[0] = Task_xx[0];
	Task_yy_back[0] = Task_yy[0];		
}

void Task_init1(void)
{
	Position.S = Task_xx1[0];
	Position.X = 0;
	Position.Y = 0;
	Position.Yaw_ = 0;	
	Task_xx_back1[0] = Task_xx1[0];
	Task_yy_back1[0] = Task_yy1[0];		
}

void Task_Plan_Single_Car(void)
{
	velmax = 20;
	if(Chassis_Odem.Center <= (Task_xx[Task_cnt]+0.005) && Chassis_Odem.Center >= (Task_xx[Task_cnt]-0.005)\
		&& angle.Z_angle<= (Task_yy[Task_cnt]+0.5) && angle.Z_angle >= (Task_yy[Task_cnt]-0.5) && Task_cnt <17\
		&& (Chassis_Speed.Omega_ == 0))
	{
		Task_cnt++;
		Position.S += Task_xx[Task_cnt];
		Position.Yaw_ += Task_yy[Task_cnt];	
		Task_xx_back[Task_cnt] = Task_xx[Task_cnt];
		Task_yy_back[Task_cnt] = Task_yy[Task_cnt];					
		Task_xx[Task_cnt] = Position.S;
		Task_yy[Task_cnt] = Position.Yaw_;
		Task_cnt_back = Task_cnt;		
	}
	if(Task_cnt == 17){
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,0);	
		Speed_Control(2,0,0);							
		Speed_Control(1,0,0);	
		HAL_Delay(1000);
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,1);
		HAL_Delay(5000);
		Task_cnt = 18;
	}
	if(Task_cnt_back == -1 && Chassis_Odem.Center <= (0.005) && Chassis_Odem.Center >= (-0.005)\
		&& angle.Z_angle <= (0.5) && angle.Z_angle >= (-0.5))
	{
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,0);
		Disabled();
		Speed_Control(2,0,0);							
		Speed_Control(1,0,0);	
		HAL_Delay(1000);		
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,1);	
		Task_cnt_back = 18;
	}
	if(Chassis_Odem.Center <= (Task_xx[Task_cnt_back]+0.005) && Chassis_Odem.Center >= (Task_xx[Task_cnt_back]-0.005)\
		&& angle.Z_angle <= (Task_yy[Task_cnt_back]+0.5) && angle.Z_angle >= (Task_yy[Task_cnt_back]-0.5)\
		&& Task_cnt_back >= 0 && (Chassis_Speed.Omega_ == 0))
	{
		Position.S -= Task_xx_back[Task_cnt_back];
		Position.Yaw_ -= Task_yy_back[Task_cnt_back];	
		Task_xx[Task_cnt_back] = Position.S;
		Task_yy[Task_cnt_back] = Position.Yaw_;
		Task_cnt_back--;

	}
}

void Task_Plan_Single_Car1(void)
{
	if(Chassis_Odem.Center <= (Task_xx1[Task_cnt1]+0.005) && Chassis_Odem.Center >= (Task_xx1[Task_cnt1]-0.005)\
		&& angle.Z_angle<= (Task_yy1[Task_cnt1]+1) && angle.Z_angle >= (Task_yy1[Task_cnt1]-1) && Task_cnt1 <5\
		&& (Chassis_Speed.Omega_ == 0))
	{
		velmax = 20;
		Task_cnt1++;
		Position.S += Task_xx1[Task_cnt1];
		Position.Yaw_ += Task_yy1[Task_cnt1];	
		Task_xx_back1[Task_cnt1] = Task_xx1[Task_cnt1];
		Task_yy_back1[Task_cnt1] = Task_yy1[Task_cnt1];					
		Task_xx1[Task_cnt1] = Position.S;
		Task_yy1[Task_cnt1] = Position.Yaw_;
		Task_cnt_back1 = Task_cnt1;		
	}
	if(Task_cnt1 == 5){
		Task_cnt1 = 6;
		Disabled();
		UrgementEn();
	}
	if(Task_cnt_back1 == -1 && Chassis_Odem.Center <= (0.005) && Chassis_Odem.Center >= (-0.005)\
		&& angle.Z_angle <= (0.5) && angle.Z_angle >= (-0.5))
	{
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,0);
		Disabled();
		Speed_Control(2,0,0);							
		Speed_Control(1,0,0);	
		HAL_Delay(1000);		
		HAL_GPIO_WritePin(GPIOC,GPIO_PIN_8,1);	
		Task_cnt_back1 = 6;
	}
	if(Chassis_Odem.Center <= (Task_xx1[Task_cnt_back1]+0.005) && Chassis_Odem.Center >= (Task_xx1[Task_cnt_back1]-0.005)\
		&& angle.Z_angle <= (Task_yy1[Task_cnt_back1]+0.5) && angle.Z_angle >= (Task_yy1[Task_cnt_back1]-0.5)\
		&& Task_cnt_back1 >= 0 && (Chassis_Speed.Omega_ == 0))
	{
		velmax = 60;
		Position.S -= Task_xx_back1[Task_cnt_back1];
		Position.Yaw_ -= Task_yy_back1[Task_cnt_back1];	
		Task_xx1[Task_cnt_back1] = Position.S;
		Task_yy1[Task_cnt_back1] = Position.Yaw_;
		Task_cnt_back1--;

	}
}
