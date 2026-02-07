/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2022 STMicroelectronics.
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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
	uint8_t mode;
	uint8_t ModifyBit;
}A1____;

typedef struct
{
	uint8_t start[2];
	uint8_t motorID;
}A1___;

typedef struct
{
	A1___ head;
	A1____ Mdata;
}A1__;

typedef struct
{
	uint8_t id;
	A1__ motor_send_data;
}A1_;
A1_ motor_t0;
typedef struct
{
	uint8_t id;
	uint8_t start[2];
	uint8_t MotorID;
}COMHead;
static uint8_t A1_Send[50];
static uint32_t crc;
typedef struct
{
	COMHead Head;
//	uint8_t start[2];
//	uint8_t MotorID;
	uint8_t Motor_Mode;
	int16_t T;
	int16_t W;
	int32_t Pos;
	int16_t K_P;
	int16_t K_w;
	uint8_t End;
	
}MasterCmdV3;
MasterCmdV3 Motor_Control_Data;
int flag;
uint32_t crc32_core(uint32_t* ptr, uint32_t len)
{
	uint32_t xbit = 0;
	uint32_t data = 0;
	uint32_t CRC32 = 0xFFFFFFFF;
	const uint32_t dwPolynomial = 0x04c11db7;
	for (uint32_t i = 0; i < len; i++)
	{
		xbit = 1 << 31;
		data = ptr[i];
		for (uint32_t bits = 0; bits < 32; bits++)
		{
			if (CRC32 & 0x80000000)
			{
				CRC32 <<= 1;
				CRC32 ^= dwPolynomial;
			}
			else
				CRC32 <<= 1;
			if (data & xbit)
				CRC32 ^= dwPolynomial;
			xbit >>= 1;
		}
	}
	return CRC32;
}
uint32_t temp;
void Motor_Date(void)
{
	Motor_Control_Data.Head.id = 0;
	Motor_Control_Data.Head.start[0] = 0xFE,Motor_Control_Data.Head.start[1] = 0xEE;  //°üÍ·
	Motor_Control_Data.Head.MotorID = 0;
	Motor_Control_Data.Motor_Mode = 5;
	Motor_Control_Data.T = 0,Motor_Control_Data.W	= 10;Motor_Control_Data.Pos = 0;
	Motor_Control_Data.K_P = 0,Motor_Control_Data.K_w = 2;
	Motor_Control_Data.End = 0xFF;
	memcpy(A1_Send,&Motor_Control_Data,sizeof(Motor_Control_Data)/8);	
	crc = crc32_core((uint32_t*)A1_Send,(int)sizeof(Motor_Control_Data)/32);
	memcpy(A1_Send+sizeof(Motor_Control_Data)/8,&crc,4);
//	HAL_UART_Transmit(&huart1,(uint8_t*)&Motor_Control_Data,sizeof(Motor_Control_Data),0xff);
	HAL_UART_Transmit(&huart1,A1_Send,sizeof(A1_Send),0xff);
//	motor_t0.id = 0;
//	motor_t0.motor_send_data.head.start[0] = 0xFE;
//	motor_t0.motor_send_data.head.start[1] = 0xEE;
//	motor_t0.motor_send_data.head.motorID = 1;
//	motor_t0.motor_send_data.Mdata.mode = 5;
//	motor_t0.motor_send_data.Mdata.ModifyBit = 0xFF;	
//	memcpy(A1_Send,&motor_t0.motor_send_data,30);
//	temp = crc32_core((uint32_t *)A1_Send,7);
//	memcpy(A1_Send+30,&temp,4);
//	HAL_UART_Transmit(&huart1,A1_Send,34,0xff);	
	HAL_Delay(5);	
}
void Send_Motor_Date(MasterCmdV3* Send_Date,uint8_t Len)
{
	for(int i=0;i<2;i++)
	{
		HAL_UART_Transmit(&huart1,(uint8_t*)Send_Date++,sizeof(Send_Date),0xff);
	}
	HAL_Delay(100);
}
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		
		Motor_Date();
		HAL_Delay(1000);
//		Send_Motor_Date(&Motor_Control_Data,sizeof(MasterCmdV3));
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
