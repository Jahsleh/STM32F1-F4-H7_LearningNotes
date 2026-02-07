
#include"./key/bsp_key.h"

void KEY_GPIO_Init(void)
{
	GPIO_InitTypeDef KEY_GPIO_Init;
	
	__HAL_RCC_GPIOA_CLK_ENABLE();
	__HAL_RCC_GPIOC_CLK_ENABLE();
	
	KEY_GPIO_Init.Mode  = GPIO_MODE_INPUT;
	KEY_GPIO_Init.Pin   = GPIO_PIN_0;
	KEY_GPIO_Init.Pull  = GPIO_NOPULL;
	KEY_GPIO_Init.Speed = GPIO_SPEED_FREQ_LOW;
	
	HAL_GPIO_Init(GPIOA,&KEY_GPIO_Init);
	
	KEY_GPIO_Init.Pin   = GPIO_PIN_13;
	HAL_GPIO_Init(GPIOC,&KEY_GPIO_Init);
}
uint8_t Key_Scan(GPIO_TypeDef* GPIOx,uint16_t GPIO_Pin);
{
	//判断案件是否被按下
	if(HAL_GPIO_ReadPin(GPIOx,GPIO_Pin) == GPIO_PIN_SET)
	{
		//按键被按下
		while(HAL_GPIO_ReadPin(GPIOx,GPIO_Pin) == GPIO_PIN_SET)
		return KEY_ON;
	}
	else
	{
		//按键未被按下
		return KEY_OFF;
	}
}
