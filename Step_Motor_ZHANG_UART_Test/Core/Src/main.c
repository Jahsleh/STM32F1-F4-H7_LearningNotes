/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2023 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Step_Motor_Control.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
extern Step_Motor Tx_Pack_Can;
extern PID_ pid_traj;
Target PosPose;
extern Fk_ Chassis_Odem;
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
int speed = 100,speed_flag = 0,count = -1;//3500
uint8_t Uart1_Rx_Buff[6],Uart2_Rx_Buff[6];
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
  MX_TIM4_Init();
  MX_TIM1_Init();
  /* USER CODE BEGIN 2 */
	HAL_Delay(1000);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2,Uart2_Rx_Buff, 6);	
	HAL_TIM_Base_Start_IT(&htim4);
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	pid_traj.Kp = 95;
	pid_traj.Ki = 0;
	pid_traj.Kd = 0;
	PosPose.S = 1;
	PosPose.X = 0;
	PosPose.Y = 0;
	PosPose.Yaw_ = 0;
	pid_traj.Vr = 0;
	pid_traj.Vl = 0;	
//	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(277-1)/2);	
//	__HAL_TIM_SetAutoreload(&htim1,277-1);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_1);
		Get_Chassis_FK_Odem();
		Trajectory_Tracking_PID(&PosPose,&Chassis_Odem,0);	
		Get_Chassis_FK_Odem();
		Speed_Control(1,speed,0,1);
//		Speed_Control(1,speed,0,1);
//		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,speed/2);	
//		__HAL_TIM_SetAutoreload(&htim1,speed);
		speed += count;
		if(speed < 1 && speed_flag == 0) 
		{
			speed_flag = 1;
			count = 1;
		}
		else if(speed > 100 && speed_flag == 1)
		{
			speed_flag = 0;
			count = -1;
		}
		HAL_Delay(20);

    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart1)
	{
		if(Uart1_Rx_Buff[2] != 0x6B)
		{
			Tx_Pack_Can.Motor_Pos[0] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;			
		}
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	}	
	if(huart == &huart2)
	{
		if(Uart2_Rx_Buff[2] != 0x6B)
		{
			Tx_Pack_Can.Motor_Pos[1] = (((int32_t)(((int32_t)Uart2_Rx_Buff[1]<<24)|((int32_t)Uart2_Rx_Buff[2]<<16)|((int32_t)Uart2_Rx_Buff[3]<<8)|((int32_t)Uart2_Rx_Buff[4]<<0))))/65535.0f;			
		}		
		HAL_UARTEx_ReceiveToIdle_DMA(&huart2,Uart2_Rx_Buff, 6);	
	}
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
//	Get_Chassis_FK_Odem();
//	Trajectory_Tracking_PID_New_V1(&PosPose,&Chassis_Odem,0);	
//	speed = speed + 10;
//	if(speed > 200) speed = 0;
//	Speed_Control(1,speed,0,1);				
//	Speed_Control(1,-speed,0,2);			//pid_traj.Vl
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
