#include"car_control.h"
#include"my_pid.h"
#include"adc.h"
#include"stdio.h"
#include"oled.h"
#include"usart.h"
#include"tcs34725.h"
#include"usart.h"


int map_memmry[4] = {0};
extern uint8_t bRxBuffer;
extern uint8_t aRxBuffer;
extern int out;
static int number_wait;
int out_pwm = 0;
static int turn_cnt = 0;


void wait_zhuanghuo(void)
{
	while(1)
	{
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1,100);	
  printf("%d \n",		HAL_ADC_GetValue(&hadc1));
		HAL_Delay(500);
		if(HAL_ADC_GetValue(&hadc1)<5000 && HAL_ADC_GetValue(&hadc1)>1800)
		{
			HAL_GPIO_WritePin(GPIOA,GPIO_PIN_3,GPIO_PIN_SET);
			break;  //Æô¶¯
		}		
	}
}

void wait_xiehuo(void)
{
	while(1)
	{
	HAL_ADC_Start(&hadc1);
	HAL_ADC_PollForConversion(&hadc1,100);		
		if(HAL_ADC_GetValue(&hadc1)<3400)
		{
			HAL_GPIO_WritePin(GPIOA,GPIO_PIN_3,GPIO_PIN_RESET);
			break;
		}
	}	
	void go_back_home(void);
}

void System_init(void)
{
//  MPU_Init();	
	HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1);	
	HAL_UART_Receive_IT(&huart3, (uint8_t *)&bRxBuffer, 1);

	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_2);
//	HAL_TIM_Base_Start_IT(&htim4);
//  HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_1);
//  HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_2);	
//	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_1);
//	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_2);	
//	__HAL_TIM_ENABLE_IT(&htim2,TIM_IT_UPDATE);
//	__HAL_TIM_ENABLE_IT(&htim3,TIM_IT_UPDATE);
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,100);	
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,100);		
}

void Motor_stop(void)
{
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);		
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);		
}

void to_turn_to(int diretion)
{
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,2100);	
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,2100);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);	
  HAL_Delay(500);	
	if(diretion == 1)
	{
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,4000);	
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,4000);
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);	
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);				
	}
	else if(diretion == 2)
	{
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,2000);	
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,6100);		
	HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);		
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);		
	}
 HAL_Delay(1000);
}

void go_back_home(void)
{
//		output1 = PID_realize(out,3);
//		output2 = PID_realize(out,3);	
//		Set_Pwm_back(output1,output2);	
}

void go_to_Phamacy(int* number)
{	
	int diretion = 0;
	if(number[4] != 0)
	{
		for(int cnt = 0;cnt < 3;cnt++)
		{
			if(number_wait == number[cnt])
			{
				if(cnt == 0 || cnt == 1) diretion = left_near_number;
				else diretion = right_near_number;
			}
		}
	}
	else if(number[3] == 0 && number[1] != 0)
	{
		for(int cnt = 0;cnt < 3;cnt++)
		{
			if(number_wait == number[cnt])
			{
				if(cnt == 0) diretion = left_near_number;
				else diretion = right_near_number;
			}
		}		
	}
	else if(number[0] == 0) diretion = number_wait;
	switch(diretion)
	{

		case left_near_number: 		
			to_turn_to(left_near_number);
				map_memmry[turn_cnt++] = left_near_number; break;
		case right_near_number:
			to_turn_to(right_near_number);
		    map_memmry[turn_cnt++] = right_near_number;break;
		default:break;
	}
}

void resive_number_waite(void)
{
		int cnt = 0;
		while(number_wait == 0 || number_wait == 10){
			if(number_wait != 0)
			{
				cnt++;
				if(cnt == 30) break;
			}
		HAL_UART_Receive_IT(&huart1, (uint8_t *)&number_wait, 1);	
		HAL_Delay(50);
		}
//    OLED_ShowDecimal(20,0,number_wait,16);
}
