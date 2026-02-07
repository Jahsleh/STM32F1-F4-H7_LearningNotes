#include "stm32f1xx_hal.h"
#include "main.h"
#define  DS18B20_DQ_OUT_HIGH       HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_SET)
#define  DS18B20_DQ_OUT_LOW        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1, GPIO_PIN_RESET)
#define  DS18B20_DQ_IN             HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1)
