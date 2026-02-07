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
#include "can.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "RGB.h"
#include "can_filter.h"
#include "Step_Motor_Control.h"
#include "Filter.h"
#include "Task_Planning.h"
#include "GetData.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
extern struct Ang angle;
extern struct Acc acclimeter;
extern struct Acc acc1;
extern struct Ang ang1;
extern float Angle_Cali[3];
extern float Accilimeter_Cali[2];
extern Fk_ Chassis_Odem;
extern PID_ pid_traj;

Target Position;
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
int redEn = 0,greenEn = 0,beepEn = 0,Speed = 0;
uint8_t Buff[100];
uint8_t Uart3Buff[3];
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
  MX_CAN1_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	CAN_Init();
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Buff,sizeof(Buff));
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3Buff,sizeof(Uart3Buff));
	HAL_TIM_Base_Start_IT(&htim1);
  HAL_TIM_OC_Start_IT(&htim1,TIM_CHANNEL_1);
	HAL_TIM_Base_Start_IT(&htim2);
	IMU_init();
  RoutineEn();	
	pid_traj.Kp = -80;
	pid_traj.Ki = 0;
	pid_traj.Kd = 0;
	Task_init();
//	Task_init1();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {	
		if(Speed == 1)
		{
			Get_Chassis_FK_Speed();
		}
//		Task_Plan_Single_Car1();
		Task_Plan_Single_Car();
		DataChange();
		angle.X_angle = ang1.X_angle - Angle_Cali[0];
		angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
		angle.Z_angle = ang1.Z_angle - Angle_Cali[2];		
		Get_Chassis_FK_Odem();	
		Trajectory_Tracking_PID_V1(&Position,&Chassis_Odem,&angle.Z_angle);		
		Speed_Control(2,pid_traj.Vl,pid_traj.Acc);							
		Speed_Control(1,pid_traj.Vr,pid_traj.Acc);			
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart1)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Buff,sizeof(Buff));
	}
	if(huart == &huart3)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3Buff,sizeof(Uart3Buff));		
	}
}
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim){
	if(htim == &htim1){
		if(redEn){
			Red();
		}
		if(greenEn){
			Green();
		}
		if(beepEn){
			Beep();
		}
	}
	if(&htim2 == htim)
	{
		Speed = 1;
	}
}
void HAL_TIM_OC_DelayElapsedCallback(TIM_HandleTypeDef *htim)
{

	if(htim == &htim1){

		if(beepEn){
			Beep();
		}

		if(redEn){
			Red();

		}

	}

}
void RoutineEn(void){
	redEn = 0,greenEn = 1,beepEn = 0;
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,9999);
}
void UrgementEn(void){
	redEn = 1,greenEn = 0,beepEn = 1;
	__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,4499);
}
void Disabled(void){
	redEn = 0,greenEn = 0,beepEn = 0;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6,0);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7,0);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8,1);
}
void CloseAll(void){

	HAL_TIM_OC_Stop_IT(&htim1, TIM_CHANNEL_1);
	HAL_TIM_Base_Stop_IT(&htim1);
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
