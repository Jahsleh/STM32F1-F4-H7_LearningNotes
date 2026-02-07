#include"oled_key.h"

int read_keypad(void)
{
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_SET);
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
		return 1;
	}
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
		return 5;
	}
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1))&&!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1))&&!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
		return 10;
	}
	
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_SET);
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
		return 2;
	}
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
		return 6;
	}
	
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_SET);
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
		return 3;
	}
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
		return 7;
	}
	
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9|GPIO_PIN_10|GPIO_PIN_11|GPIO_PIN_8, GPIO_PIN_RESET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_9,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_10,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_11,GPIO_PIN_SET);
	HAL_GPIO_WritePin(GPIOA,GPIO_PIN_12,GPIO_PIN_RESET);
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)))
		return 4;
	}
	
	if(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
	{
		HAL_Delay(10);
		while(!(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_1)))
		return 8;
	}
	return 9;
}

void led_danliushuideng(void)
{
	while(1)
	{
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_2);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_2);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
		HAL_Delay(500);	
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
		HAL_Delay(500);	
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
		HAL_Delay(500);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		HAL_Delay(500);	
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		HAL_Delay(500);
		break;
	}
}

void led_shuangliushuideng(void)
{	
	while(1)
	{
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
		HAL_Delay(1000);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_0);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);
		HAL_Delay(1000);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_2);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
		HAL_Delay(1000);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_2);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_3);
		HAL_Delay(1000);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		HAL_Delay(1000);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_4);
		HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
		HAL_Delay(1000);
	}	
}
