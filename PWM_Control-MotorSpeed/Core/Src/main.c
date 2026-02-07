/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include"driver_icm20602.h"
#include"mpu6050.h"
#include<string.h>
#include"ANO_DT.h"
#include"oled.h"
#include"pwm_speed.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
extern SPI_HandleTypeDef hspi2;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint8_t aRxBuffer;			//接收中断缓冲
uint8_t Uart1_Rx_Cnt = 0;		//接收缓冲计数
uint8_t Uart1_RxBuff[256];		//接收缓冲
uint8_t	cAlmStr[] = "数据溢出(大于256)\r\n";
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();
  MX_SPI2_Init();
  MX_I2C1_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);            // 定时器1通道1开始产生pwm信号
//	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);            // 定时器1通道4开始产生pwm信号
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_1); // 开启编码器A
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_2); // 开启编码器B     
//	HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_1); // 开启编码器A
//  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_2); // 开启编码器B 
 
 __HAL_TIM_CLEAR_IT(&htim2,TIM_IT_UPDATE);
  HAL_TIM_Base_Start_IT(&htim2);	// 使能定时器2中断
	int MotorOutput = 10;
	OLED_Init();
	OLED_CLS();
	icm20602_init_spi();
//	MPU_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//		for(MotorOutput = 0;MotorOutput<=7200;MotorOutput++)
//		{
		icm20602_acc_angle();
//		printf("x轴角度是:%f    y轴角度是:%f\n", angle_x,angle_y);  
		OLED_ShowDecimal(60,0,angle_x,16);
		OLED_ShowDecimal(60,3,angle_y,16);
		printf("右编码器计数值为%d    右轮速度为%lfcm/s    左编码器计数值为%d     左轮速度为%lfcm/s\n",encoder_right,speed_right,encoder_left,speed_left);
		
//    OLED_ShowDecimal(0,0,speed_right,16);
//		OLED_ShowDecimal(0,3,speed_left,16);
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 6000);
//		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, MotorOutput);
//	  mpu6050_acc_angle();
//		printf("mpu角度x：%f   mpu角度y：%f\n",mpu6050_angle_x,mpu6050_angle_y);
//	  sent_data(angle_x*100,angle_y*100,0,1);
//		sent_data(mpu6050_angle_x*100,mpu6050_angle_y*100,0,1);
		HAL_Delay(1000);
		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1,2000);
		HAL_Delay(1000);
//		}
//		for(MotorOutput = 7200;MotorOutput>=0;MotorOutput--)
//		{
//   	icm20602_acc_angle();
////		printf("x轴角度是:%f    y轴角度是:%f\n", angle_x,angle_y); 
//		OLED_ShowDecimal(60,0,angle_x,16);
//		OLED_ShowDecimal(60,3,angle_y,16);			
//		printf("右编码器计数值为%d    右轮速度为%lfcm/s    左编码器计数值为%d     左轮速度为%lfcm/s\n",encoder_right,speed_right,encoder_left,speed_left);
//		
////    OLED_ShowDecimal(0,0,speed_right,16);
////		OLED_ShowDecimal(0,3,speed_left,16);
//		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, MotorOutput);
////		__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, MotorOutput);
////		mpu6050_acc_angle();
////		printf("mpu角度x：%f   mpu角度y：%f\n",mpu6050_angle_x,mpu6050_angle_y);
////		sent_data(angle_x*100,angle_y*100,0,1);
////		sent_data(mpu6050_angle_x*100,mpu6050_angle_y*100,0,1);
//		HAL_Delay(5);
//		}
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
/* Prevent unused argument(s) compilation warning */
UNUSED(huart);
/* NOTE: This function Should not be modified, when the callback is needed,
the HAL_UART_TxCpltCallback could be implemented in the user file
*/
	
	if(Uart1_Rx_Cnt >= 255) //溢出判断
	{
		Uart1_Rx_Cnt = 0;
		memset(Uart1_RxBuff,0x00,sizeof(Uart1_RxBuff));
		HAL_UART_Transmit(&huart1, (uint8_t *)&cAlmStr, sizeof(cAlmStr),0xFFFF);	
	}
	else
	{
		Uart1_RxBuff[Uart1_Rx_Cnt++] = aRxBuffer; //接收数据转存
		if((Uart1_RxBuff[Uart1_Rx_Cnt-1] == 0x0A)||(Uart1_RxBuff[Uart1_Rx_Cnt-2] == 0x0D)) //判断结束位
		{
		HAL_UART_Transmit(&huart1, (uint8_t *)&Uart1_RxBuff, Uart1_Rx_Cnt,0xFFFF); //将收到的信息发送出去
		while(HAL_UART_GetState(&huart1) == HAL_UART_STATE_BUSY_TX);
		Uart1_Rx_Cnt = 0;
		memset(Uart1_RxBuff,0x00,sizeof(Uart1_RxBuff)); //清空数组
		}
	}
	HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1); //再开启接收中断
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
