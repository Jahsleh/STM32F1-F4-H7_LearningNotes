/*
 * RGB.c
 *
 *  Created on: Jul 5, 2023
 *      Author: 25477
 */
#define LED_ON 1
#define LED_OFF 0
#define Beep_ON 0
#define Beep_OFF 1
#include "RGB.h"

void Red(void){
	HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_6);;//接红
}
void Green(void){
	HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_7);;//接绿
}

void Beep(void){
	HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_8);
}

void Delay(int value){
	int i,j;
	for( i=value;i>0;i--){
		for(j = value;j>0;j--){}
			;
	}

}

