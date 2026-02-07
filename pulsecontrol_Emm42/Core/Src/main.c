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
#include "RGB.h"
#include "Filter.h"
#include "Task_Planning.h"
#include "GetData.h"
#include "stdio.h"
#include "string.h"
#include "IQmathLib.h"
//#include "pid_reg3.h"
//#include "pi_reg4.h"
//#include "pid_grando.h"
#include "pi.h"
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
Target Position;
PI_CONTROLLER PI;

extern Step_Motor Tx_Pack_RS485;
extern Fk_ Chassis_Odem;
extern PID_ pid_traj;
extern struct Ang angle;
extern struct Acc acclimeter;
extern struct Acc acc1;
extern struct Ang ang1;
extern float Angle_Cali[3];
extern float Accilimeter_Cali[2];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Uart1_Rx_Buff[6],Buff[100];
int redEn = 0,greenEn = 0,beepEn = 0;
float speed = 0,GuiJi = 0,Timer2_flag = 0;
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
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_TIM8_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
	HAL_Delay(1000);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Buff,sizeof(Buff));
//	HAL_TIM_Base_Start_IT(&htim2);
//	HAL_TIM_Base_Start_IT(&htim3);
//  HAL_TIM_OC_Start_IT(&htim3,TIM_CHANNEL_1);	
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
//	IMU_init();
//  Disabled();	
	Position.S = 0.6;
	Position.Yaw_ = 0;
	pid_traj.Kp_pos = 5;
	pid_traj.Kp_theta = 0.02;
	pid_traj.Kd_theta = 0.1;
/*
	PI.Kp = _IQ(3);
	PI.Ki = _IQ(0);
	PI.Umax = _IQ(5);
	PI.Umin = _IQ(-5);
*/
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
//		HAL_GPIO_TogglePin(GPIOD,GPIO_PIN_15);
//		if(Timer2_flag == 1)
//		{
//			Get_Chassis_FK_Speed();
//			Timer2_flag = 0;
//		}
//		Task_Plan_Single_Car();
//		DataChange();
//		angle.X_ale = ang1.X_angle - Angle_Cali[0];
//		angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
//		angle.Z_angle = ang1.Z_angle - Angle_Cali[2];				
//		Trajectory_Tracking_PID_V1(&Position,&Chassis_Odem,&angle.Z_angle);
		ControlSpeed(1,pid_traj.M2);
//		ControlSpeed(2,pid_traj.M1);				
		HAL_Delay(1);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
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
		memcpy(Tx_Pack_RS485.Rx_Pack,Uart1_Rx_Buff,sizeof(Uart1_Rx_Buff));
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	}	
	if(huart == &huart3)
	{
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Buff,sizeof(Buff));
	}	
}
float acclation = 0.005,input1 = 0,input2 = 0,V_MAX = 0.1;
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim == &htim2)
	{
//	float vr,vl,V_Center,W_Center = 0;
	Timer2_flag = 1;
	int relod = __HAL_TIM_GET_AUTORELOAD(&htim8);
	int f_clk = 168000000/(168-1)/(relod+1);
	speed = f_clk/3200.0f;
	GuiJi = GuiJi + 0.05f*speed;
/*
	if(fabs(pid_traj.Vr) >= V_MAX)
	{
		if(pid_traj.Vr > 0)input1 += acclation;
		else if(pid_traj.Vr < 0)input1 -= acclation;
		if(input1 <= V_MAX && input1 >= 0)input1 = V_MAX;
		else if(input1 >= -V_MAX && input1 <= 0)input1 = -V_MAX;
	}
	else 
	{
		input1 = pid_traj.Vr;
	}
	if(fabs(pid_traj.Vl) >= V_MAX)
	{
		if(pid_traj.Vl > 0)input2 += acclation;
		else if(pid_traj.Vl < 0)input2 -= acclation;
		if(input2 <= V_MAX && input2 >= 0)input2 = V_MAX;
		else if(input2 >= -V_MAX && input2 <= 0)input2 = -V_MAX;
	}	
	else 
	{
		input2 = pid_traj.Vl;
	}	
*/
/*
	PI.Ref = _IQ(Position.S);
	PI.Fbk = _IQ(Chassis_Odem.Center);
	PI_MACRO(PI);
	V_Center = PI.Out;
	vr = V_Center + W_Center;
	vl = V_Center - W_Center;
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = Minos_Pilos_SiShiWuRu(&vl);	
*/
	ControlSpeed(1,pid_traj.M1);
	ControlSpeed(2,pid_traj.M2);		
	}
	if(htim == &htim3){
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
	__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,9999);
}
void UrgementEn(void){
	redEn = 1,greenEn = 0,beepEn = 1;
	__HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,4499);
}
void Disabled(void){
	redEn = 0,greenEn = 0,beepEn = 0;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7,0);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_8,1);
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_9,0);
}
void CloseAll(void){

	HAL_TIM_OC_Stop_IT(&htim3, TIM_CHANNEL_1);
	HAL_TIM_Base_Stop_IT(&htim3);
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
