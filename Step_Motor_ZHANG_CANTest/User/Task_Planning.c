#include "Task_Planning.h"
#include "gpio.h"
#include "Step_Motor_Control.h"
#include "changeuart.h"

float Task_xx[3] = {0.875,0,0.55},Task_yy[3] = {0,90,0};
float Task_xx_back[3],Task_yy_back[3];
int Task_cnt = 0,Task_cnt_back,Task_flag = 0;

extern Fk_ Chassis_Odem;
extern Target PosPose;
extern Step_Motor Tx_Pack_Can;

void Task_init(void)
{
	while(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_8) == GPIO_PIN_SET)
	{
		PosPose.S = Task_xx[0];
		PosPose.X = Task_yy[0];
		PosPose.Y = 0;
		PosPose.Yaw_ = 0;	
		Task_xx_back[0] = Task_xx[0];
		Task_yy_back[0] = Task_yy[0];		
	}	
}

void Task_Plan_Single_Car(void)
{
		if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_8) == GPIO_PIN_RESET)
		{
			if(Chassis_Odem.Center <= (Task_xx[Task_cnt]+0.005) && Chassis_Odem.Center >= (Task_xx[Task_cnt]-0.005)\
				&& JY901_data.angle.angle[2] <= (Task_yy[Task_cnt]+0.5) && JY901_data.angle.angle[2] >= (Task_yy[Task_cnt]-0.5) && Task_cnt <2)
			{
				Task_cnt++;
				PosPose.S += Task_xx[Task_cnt];
				PosPose.Yaw_ += Task_yy[Task_cnt];	
				Task_xx_back[Task_cnt] = Task_xx[Task_cnt];
				Task_yy_back[Task_cnt] = Task_yy[Task_cnt];					
				Task_xx[Task_cnt] = PosPose.S;
				Task_yy[Task_cnt] = PosPose.Yaw_;
				Task_cnt_back = Task_cnt;		
			}
		}
		if(HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_8) == GPIO_PIN_SET)
		{
			if(Chassis_Odem.Center <= (Task_xx[Task_cnt_back]+0.005) && Chassis_Odem.Center >= (Task_xx[Task_cnt_back]-0.005)\
				&& JY901_data.angle.angle[2] <= (Task_yy[Task_cnt_back]+0.5) && JY901_data.angle.angle[2] >= (Task_yy[Task_cnt_back]-0.5)\
				&& Task_cnt_back >= 0)
			{
				PosPose.S -= Task_xx_back[Task_cnt_back];
				PosPose.Yaw_ -= Task_yy_back[Task_cnt_back];	
				Task_xx[Task_cnt_back] = PosPose.S;
				Task_yy[Task_cnt_back] = PosPose.Yaw_;
				Task_cnt_back--;
			}
		}	
}
