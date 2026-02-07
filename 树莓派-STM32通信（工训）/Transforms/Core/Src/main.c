/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2023 STMicroelectronics.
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
#include "dma.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#define RXDMASIZE 4
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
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
uint8_t *DataTrans(uint8_t *buff);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t s_buff[4],value[2];
uint8_t hello[] = {0x0a,0x01,0x0b};
uint8_t hello1[] = "Hello, DMA transmit\n";
uint8_t RevFlag = 0;
extern DMA_HandleTypeDef hdma_usart1_rx;
#include "stdio.h"

// 重定向print start

int __io_putchar(int ch)

{

//具体哪个串口可以更改USART1为其它串�???????????????

	while ((USART2->SR & 0X40) == 0); //循环发�??,直到发�?�完�???????????????

	USART2->DR = (uint8_t) ch;

	return ch;

}



//_write函數在syscalls.c中， 使用__weak定義�??????????????? �???????????????以可以直接在其他文件中定義_write函數

__attribute__((weak)) int _write(int file, char *ptr, int len)

{

	int DataIdx;

	for (DataIdx = 0; DataIdx < len; DataIdx++)

	{

		__io_putchar(*ptr++);

	}

	return len;

}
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
  MX_DMA_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  __HAL_UART_DISABLE_IT(&huart1, UART_IT_TC);
  __HAL_UART_DISABLE_IT(&huart1, UART_IT_RXNE);

//  __HAL_UART_ENABLE_IT(&huart1,UART_IT_IDLE);//打开串口空闲中断
//  HAL_UART_Receive_DMA(&huart1,s_buff, RXDMASIZE); //串口1DMA接收数据
  HAL_UARTEx_ReceiveToIdle_DMA(&huart1,s_buff, RXDMASIZE);
  HAL_UART_Transmit(&huart1,hello,sizeof(hello),0xff);
  HAL_Delay(10);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
//	  HAL_UART_Transmit(&huart1, hello, sizeof(hello),0xff);
//	  HAL_Delay(500);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//	  if(RevFlag == 1)
//	  {
//	     RevFlag = 0;
//	     HAL_UART_Transmit(&huart1,s_buff,sizeof(s_buff),0xff);
//	  }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);
  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 72;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size){
	if(huart->Instance == USART1){
//		HAL_UART_DMAStop(huart);

		printf("x = %d,y = %d\r\n",s_buff[1],s_buff[2]);

//		DataTrans(buff);

//		printf("x = %d,y = %d",value[0],value[1]);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,s_buff, RXDMASIZE);

	}

}

//void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
//{
//	if(huart->Instance == USART1){
//
//			HAL_UART_Transmit(&huart1,"error",5,0xff);
//	//		printf("x:%d,y:%d",value[0],value[1]);
//			if(__HAL_UART_GET_FLAG(&huart1,UART_FLAG_ORE))//溢出标志
//			{
//			  uint32_t temp = USART1->SR;
//			  temp = USART1->DR;
//			}
//			HAL_UARTEx_ReceiveToIdle_DMA(&huart1,s_buff, RXDMASIZE);
//	}
//}
//uint8_t *DataTrans(uint8_t *buff){
//	for(int i=0; i<RXDMASIZE-3;i++){
//		if(buff[i] == 0x01 && buff[i+3] == 0x02){
//			value[0] = buff[i+1];
//			value[1] = buff[i+2];
//		}
//	}
//	return value;
//}

//int DMA_Usart1_RxSize;
//void UART_IDLECallBack(UART_HandleTypeDef *huart)
//{
//    uint32_t temp;
//  /*uart1 idle processing function*/
//    if(huart == &huart1)
//    {
//      if((__HAL_UART_GET_FLAG(huart,UART_FLAG_IDLE) != RESET))
//      {
//        __HAL_UART_CLEAR_IDLEFLAG(&huart1);//清除标志位
//        /*your own code*/
//        HAL_UART_DMAStop(&huart1);//停止DMA
//        DMA_Usart1_RxSize = RXDMASIZE - __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);// 获取DMA中传输的数据个数
//        RevFlag = 1;
//        HAL_UART_Receive_DMA(&huart1,s_buff, RXDMASIZE); //开启下次接收
//      }
//     }
//}
//void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
//{
//  if(huart->Instance == USART1){
//	  printf("transmit successfully\n");
//  }
//}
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
