/*
 * RGB.h
 *
 *  Created on: Jul 5, 2023
 *      Author: 25477
 */

#ifndef RGB_RGB_H_
#define RGB_RGB_H_
#include "stm32f4xx.h"
extern TIM_HandleTypeDef htim1;

void Red(void);
void Green(void);
void Beep(void);
void Delay(int value);

#endif /* RGB_RGB_H_ */
