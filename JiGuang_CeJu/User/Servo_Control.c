#include "Servo_Control.h"
#include "myus.h"
#include "tim.h"
#include "stdio.h"
#include "string.h"
#include "math.h"


//__IO uint16_t IC2Value[4];
//__IO uint16_t IC1Value[4];
//__IO float DutyCycle[4];
//__IO float Frequency[4];

void Yaw_Servo_Control(int8_t Mic_Angle)
{
//	Mic_Angle = Mic_Angle<0?-Mic_Angle:Mic_Angle;
	if(Mic_Angle < 0) __HAL_TIM_SetCompare(&htim2, Yaw_Servo,(Mic_Angle*Servo_PWM_1du)+1535);
	else if(Mic_Angle == 0) __HAL_TIM_SetCompare(&htim2, Yaw_Servo,(Mic_Angle*Servo_PWM_1du)+1500);
	else if(Mic_Angle > 0) __HAL_TIM_SetCompare(&htim2, Yaw_Servo,(Mic_Angle*Servo_PWM_1du)+1490);
	HAL_Delay(1000);
	__HAL_TIM_SetCompare(&htim2, JiGuabfbi_Servo, JiGuabfbi_ON);
	HAL_Delay(1000);
}
uint16_t juli;
void Picture_HMI_Show(int8_t angle)
{
//	angle = angle<0?-angle:angle;
	uint16_t x = 300,y;
	y = 136-255*sin(angle*3.14/180);
	printf("cls WHITE\xff\xff\xff");
	printf("page measure\xff\xff\xff");
	printf("cirs %d,%d,4,RED\xff\xff\xff",x,y);
	printf("line 40,136,%d,%d,RED\xff\xff\xff",x,y);
	juli = (uint16_t)(275/cos(angle*3.14/180));
	printf("n0.val=%d\xff\xff\xff",juli);
	printf("n1.val=%d\xff\xff\xff",angle);
	

}
//void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef* htim)
//{
//	if(htim == &htim8)
//	{
//		IC1Value[0] = HAL_TIM_ReadCapturedValue(&htim8,TIM_CHANNEL_1);
////		IC2Value[0] = HAL_TIM_ReadCapturedValue(&htim8,TIM_CHANNEL_2);			
//		if(IC1Value[0] == 1)
//		{
//			DutyCycle[0] =  (IC1Value[0]); //(float)((IC2Value[0]+1) * 100) /
//			Frequency[0] = 168000000/168/(float)(IC1Value[0]+1);
//		}
//		else
//		{
//			DutyCycle[0] = 0;
//			Frequency[0] = 0;
//		}									
//	}
//	else if(htim == &htim1)
//	{
//		IC1Value[2] = HAL_TIM_ReadCapturedValue(&htim1,TIM_CHANNEL_1);
////		IC2Value[2] = HAL_TIM_ReadCapturedValue(&htim1,TIM_CHANNEL_2);					
//		if(IC1Value[2] == 1)
//		{
//			DutyCycle[2] =  (IC1Value[2]); //(float)((IC2Value[2]+1) * 100) /
//			Frequency[2] = 168000000/168/(float)(IC1Value[2]+1);
//		}
//		else
//		{
//			DutyCycle[2] = 0;
//			Frequency[2] = 0;
//		}
//	}	
//}
