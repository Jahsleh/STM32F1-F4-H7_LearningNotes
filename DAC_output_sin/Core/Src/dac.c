/**
  ******************************************************************************
  * @file    dac.c
  * @brief   This file provides code for the configuration
  *          of the DAC instances.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2021 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under BSD 3-Clause license,
  * the "License"; You may not use this file except in compliance with the
  * License. You may obtain a copy of the License at:
  *                        opensource.org/licenses/BSD-3-Clause
  *
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "dac.h"

/* USER CODE BEGIN 0 */
#include"math.h"
#include "dds.h"
uint16_t Dat[100];
volatile uint16_t        dds_lut[LUT_MAX_LENGTH];
#define DAC_AMP                         (uint16_t)1600
#define LUT_MAX_LENGTH                  (uint32_t)4096
/* USER CODE END 0 */

DAC_HandleTypeDef hdac;
DMA_HandleTypeDef hdma_dac_ch2;

/* DAC init function */
void MX_DAC_Init(void)
{
  DAC_ChannelConfTypeDef sConfig = {0};

  /** DAC Initialization
  */
  hdac.Instance = DAC;
  if (HAL_DAC_Init(&hdac) != HAL_OK)
  {
    Error_Handler();
  }
  /** DAC channel OUT2 config
  */
  sConfig.DAC_Trigger = DAC_TRIGGER_T8_TRGO;
  sConfig.DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
  if (HAL_DAC_ConfigChannel(&hdac, &sConfig, DAC_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }

}

void HAL_DAC_MspInit(DAC_HandleTypeDef* dacHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(dacHandle->Instance==DAC)
  {
  /* USER CODE BEGIN DAC_MspInit 0 */

  /* USER CODE END DAC_MspInit 0 */
    /* DAC clock enable */
    __HAL_RCC_DAC_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**DAC GPIO Configuration
    PA5     ------> DAC_OUT2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* DAC DMA Init */
    /* DAC_CH2 Init */
    hdma_dac_ch2.Instance = DMA2_Channel4;
    hdma_dac_ch2.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_dac_ch2.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_dac_ch2.Init.MemInc = DMA_MINC_ENABLE;
    hdma_dac_ch2.Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
    hdma_dac_ch2.Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
    hdma_dac_ch2.Init.Mode = DMA_CIRCULAR;
    hdma_dac_ch2.Init.Priority = DMA_PRIORITY_HIGH;
    if (HAL_DMA_Init(&hdma_dac_ch2) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(dacHandle,DMA_Handle2,hdma_dac_ch2);

  /* USER CODE BEGIN DAC_MspInit 1 */

  /* USER CODE END DAC_MspInit 1 */
  }
}

void HAL_DAC_MspDeInit(DAC_HandleTypeDef* dacHandle)
{

  if(dacHandle->Instance==DAC)
  {
  /* USER CODE BEGIN DAC_MspDeInit 0 */

  /* USER CODE END DAC_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_DAC_CLK_DISABLE();

    /**DAC GPIO Configuration
    PA5     ------> DAC_OUT2
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_5);

    /* DAC DMA DeInit */
    HAL_DMA_DeInit(dacHandle->DMA_Handle2);
  /* USER CODE BEGIN DAC_MspDeInit 1 */

  /* USER CODE END DAC_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
void SineWave(uint32_t length)
{ 
	uint16_t i; 
	for( i=0;i<100;i++) 
	{ 
		Dat[i]=(uint16_t)((2047*sin(i*2*3.1416/100))+2048);//生成正弦数据 *sin(i*2*3.1416/100))+2048); 
	}
}
void getNewWaveLUT(uint32_t length, uint8_t type)
{
	if (type == SINE_WAVE)
	{
		float sin_step = 2.0f * 3.14159f / (float)(length-1);
		for (uint16_t i = 0; i < length; i++)
		{
			dds_lut[i] = (uint16_t)(DAC_AMP+(DAC_AMP*sinf(sin_step*(float)i)));
		}
	}
	
	else if (type == SQUARE_WAVE)
	{
		for(uint16_t i = 0; i < length / 2; i++)
		{
			dds_lut[i] = DAC_AMP*2;
			dds_lut[i + (length / 2)] = 0;
		}
	}
	
	else if (type == TRIANGLE_WAVE)
	{
		uint16_t tri_step = DAC_AMP*2 / (length/2);
		
		for(uint16_t i = 0; i < length / 2; i++)
		{
			dds_lut[i] = DAC_AMP*2 - tri_step*i;
			dds_lut[length - i - 1] = dds_lut[i];
		}
	}
	else  if (type == SINC_WAVE)
	{
		float sin_step = 2.0f * 3.14159f / (float)(length-1);
		for (uint16_t i = (length/2); i < length; i++)
		{
			dds_lut[i] = (uint16_t)(DAC_AMP + DAC_AMP * sinf(sin_step * (float)i) / (sin_step * (float)i));
			dds_lut[length - i - 2] = dds_lut[i];
		}
		dds_lut[(length/2)-1] = 2*DAC_AMP;
	}
	else if (type == EXP_WAVE)
	{
		float exp_step =  DAC_AMP*4 / length;
		for(uint16_t i = 0; i < length; i++)
		{
			dds_lut[i] = DAC_AMP*2*(1-pow(2.82, -(exp_step*i / DAC_AMP)));
		}		
		
	}
	
}
/* USER CODE END 1 */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
