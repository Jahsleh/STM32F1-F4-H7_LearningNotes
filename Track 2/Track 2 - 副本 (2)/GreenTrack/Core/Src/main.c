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
#include "stdio.h"
#include "string.h"
#include "tjc_usart_hmi.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define BiLi -0.09366
#define Cen_X  153
#define Cen_Y  147
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern Target target_pos;
extern YunTai YunTai_1;
extern Step_Motor Tx_Pack_RS485;
extern PID_ pid_traj;
extern float YunTai_yaw2[7],YunTai_pitch2[7],Target_Pos[2];
int Noise_Light_Flag = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Data_Handle(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Uart1_Rx_Buff[6],Uart3_Rx_Buff[6];
char Tx_Data[50];
uint8_t Rx_Data[5];
uint8_t Start_State = 0;
uint8_t Cmd1 = 0xff;
uint8_t UART3_TX_Data[3];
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
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
	YunTai_Enable();
	HAL_Delay(1000);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3_Rx_Buff, 6);	
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
	initRingBuff();		//初始化环形缓冲区
	NoiseLight_Urgent_Init();
  HAL_UART_Receive_IT(&huart2, RxBuff, 1);	//打开串口接收中断
	pid_traj.Kp_pos = 0.00095;
	pid_traj.Kp_theta = 0.0095;
//	pid_traj.Kd_pos = 0.0015;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		while(!Start_State){
			strcpy(Tx_Data,"Please click start");
			TJCPrintf("t2.txt=\"%s\"",Tx_Data);
			Cmd1 = Packet_Parsing();
			if(Cmd1 == 0x00){
				Start_State = 1;
			}else if(Cmd1 == 0x02){
				Start_State = 1;
			}
		}
		if(Cmd1 == 0x00 ){
			strcpy(Tx_Data,"Running Track");
			TJCPrintf("t2.txt=\"%s\"",Tx_Data);	
			YunTai_Enable();	
			YunTai_Tracking_PID_Green(&YunTai_1);
			ControlSpeed(3,pid_traj.M1);
			ControlSpeed(4,pid_traj.M2);	

		}else if(Cmd1 == 0x02){
			strcpy(Tx_Data,"Running Disable");
			TJCPrintf("t2.txt=\"%s\"",Tx_Data);	
			YunTai_Disable();	
			NoiseLigth_Urgent_Off();			
		}
		else if(Cmd1 == 0x11){
			strcpy(Tx_Data,"RunningPause");
			TJCPrintf("t2.txt=\"%s\"",Tx_Data);	
			YunTai_Enable();	
			ControlSpeed(3,0);
			ControlSpeed(4,0);
			pid_traj.M1 = 0;
			pid_traj.M2 = 0;
			NoiseLigth_Urgent_Off();
		}else if(Cmd1 == 0xff){
			ControlSpeed(3,0);
			ControlSpeed(4,0);
			pid_traj.M1 = 0;
			pid_traj.M2 = 0;
			NoiseLigth_Urgent_Off();
//			if(YunTai_1.Error_x>=3 || YunTai_1.Error_x<= || YunTai_1.Error_y>=10 || YunTai_1.Error_y>=10){
//				Cmd1 = 0x00;
//			}
//			if((YunTai_1.Error_x)^2 + (YunTai_1.Error_y)^2 >25){
//				Cmd1 = 0x00;
//			}
		}
		Cmd1 = Packet_Parsing();	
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


void Data_Handle(void){
		if(Uart3_Rx_Buff[0] == 0x0a && Uart3_Rx_Buff[5] == 0x0b){
				YunTai_1.Error_x = (int16_t)Uart3_Rx_Buff[1]<<8|Uart3_Rx_Buff[2];
				YunTai_1.Error_y = (int16_t)Uart3_Rx_Buff[3]<<8|Uart3_Rx_Buff[4];
				if(Uart3_Rx_Buff[2] == 0 && Uart3_Rx_Buff[1] == 0 && Uart3_Rx_Buff[4] == 0 && Uart3_Rx_Buff[3] == 0)
				{
					NoiseLigth_Urgent_Off();
					Noise_Light_Flag = 1;
				}
				else 
				{
					Noise_Light_Flag = 0;
				}
		}
}
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
//	if(huart == &huart1)
//	{
//		memcpy(Tx_Pack_RS485.Rx_Pack,Uart1_Rx_Buff,sizeof(Uart1_Rx_Buff));
//		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
//	}
	 if(huart == &huart3)
	{
		Data_Handle();
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3_Rx_Buff, 6);	
		
	}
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
