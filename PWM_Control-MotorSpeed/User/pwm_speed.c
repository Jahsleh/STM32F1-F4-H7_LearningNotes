#include"pwm_speed.h"
#include"tim.h"
#include"usart.h"
#include"oled.h"

short  encoder_right,encoder_left,direction_right,direction_left;
double speed_right,speed_left;

void HAL_TIM_11PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim == (&htim2))
	{
		encoder_right = (short)(__HAL_TIM_GET_COUNTER(&htim4));  //A1-----右电机编码器计数的数
//		encoder_left = -(short)(__HAL_TIM_GET_COUNTER(&htim3));   //A2-----左电机编码器计数的数
	
		speed_right = ((((double)(encoder_right/4))/(234.3))*(6.5*3.141592))/0.01;
		speed_left = ((((double)(encoder_left/4))/(234.3))*(6.5*3.141592))/0.01;
		
		__HAL_TIM_SET_COUNTER(&htim4,0);  // 计数器清零
//		__HAL_TIM_SET_COUNTER(&htim3,0);  // 计数器清零
  HAL_TIM_Base_Start_IT(&htim2);	// 使能定时器2中断		
	}
}
//微秒级的延时
void delay_us(uint32_t delay_us)
{
  volatile unsigned int num;
  volatile unsigned int t;


  for (num = 0; num < delay_us; num++)
  {
    t = 11;
    while (t != 0)
    {
      t--;
    }
  }
}
//毫秒级的延时
void delay_ms(uint16_t delay_ms)
{
  volatile unsigned int num;
  for (num = 0; num < delay_ms; num++)
  {
    delay_us(1000);
  }
}
