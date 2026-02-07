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
float BiLi_X,BiLi_Y,Cen_X,Cen_Y;
//右下角的参数
//#define BiLi_X -0.09066
//#define BiLi_Y	-0.09066
//#define Cen_X  150
//#define Cen_Y  138

//左下角的参数
//#define BiLi_X -0.08866
//#define BiLi_Y	-0.09166
//#define Cen_X  153	//zuo +32
//#define Cen_Y  142

//右上角参数
//#define BiLi_X -0.09366
//#define BiLi_Y	-0.08866
//#define Cen_X  150
//#define Cen_Y  148

//左上角参数
//#define BiLi_X -0.09366
//#define BiLi_Y	-0.08866
//#define Cen_X  153
//#define Cen_Y  150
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
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Data_Handle(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Uart1_Rx_Buff[6],Uart3_Rx_Buff[22];
char Tx_Data[50];
uint8_t Rx_Data[5];
uint8_t Start_State = 0,Select_Mode = 0,Stop_State = 0;
uint8_t Cmd1 = 0xff,Cmd2 = 0xff;
uint8_t flag1;
uint8_t UART3_TX_Data[3];
extern uint8_t cnt1,cnt,cnt2,finsh;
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
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3_Rx_Buff, 22);	
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim8,TIM_CHANNEL_1);
	initRingBuff();		//初始化环形缓冲区
  HAL_UART_Receive_IT(&huart2, RxBuff, 1);	//打开串口接收中断
	pid_traj.Kp_pos = 0.001;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
		/*
		if(flag1 == 0){
			YunTai_Enable();
		}else{
			YunTai_Disable();
		}
		*/
		while(!Select_Mode){
			Stop_State = 0;
			strcpy(Tx_Data,"Please select mode");
			TJCPrintf("t4.txt=\"%s\"",Tx_Data);
			Cmd1 = Packet_Parsing();
			if(Cmd1 == 0x03||Cmd1 == 0x04||Cmd1 == 0x05||Cmd1 == 0x06){
				Select_Mode = 1;
			}
			if(Cmd1 == 0x01||Cmd1 == 0x02){
				Select_Mode = 1;
				Start_State = 1;
			}
		}
		while(!Start_State){
			strcpy(Tx_Data,"Please click start");
			TJCPrintf("t4.txt=\"%s\"",Tx_Data);
			Cmd2 = Packet_Parsing();
			if((Cmd1 == 0x03||Cmd1 == 0x04||Cmd1 == 0x05||Cmd1 == 0x06) && Cmd2 == 0x00){
				Start_State = 1;
			}
		}
		if(Cmd2 == 0x00 && (Cmd1 == 0x03||Cmd1 == 0x04||Cmd1 == 0x05||Cmd1 == 0x06)){
			if(Cmd1 == 0x03){
				strcpy(Tx_Data,"Runing Mode1");
				TJCPrintf("t4.txt=\"%s\"",Tx_Data);
				YunTai_Moshi1();
				Get_Real_Position(3);
				Get_Real_Position(4);
				YunTai_1.ZeroYaw =  Tx_Pack_RS485.Motor_Pos[2];
				YunTai_1.ZeroPitc =  Tx_Pack_RS485.Motor_Pos[3];
				YunTai_Tracking_PID(&target_pos,&YunTai_1);
			}else if(Cmd1 == 0x04){
				strcpy(Tx_Data,"Runing Mode2");
				TJCPrintf("t4.txt=\"%s\"",Tx_Data);
				YunTai_Moshi2();
				YunTai_Tracking_PID(&target_pos,&YunTai_1);
			}else if(Cmd1 == 0x05){
				strcpy(Tx_Data,"Runing Mode3");
				TJCPrintf("t4.txt=\"%s\"",Tx_Data);
				YunTai_Moshi3();	
				YunTai_Tracking_PID(&target_pos,&YunTai_1);				
			}else if(Cmd1 == 0x06){
				uint8_t temp[3] = {0x0a,0x01,0x0b};
				strcpy(Tx_Data,"Runing Mode4");
				TJCPrintf("t4.txt=\"%s\"",Tx_Data);	
				HAL_UART_Transmit(&huart3,temp,3,0xffff);
				YunTai_Moshi4();
				YunTai_Tracking_PID(&target_pos,&YunTai_1);
			}
		}
		else if(Cmd1 == 0x01)
		{
			strcpy(Tx_Data,"Runing Reset");
			TJCPrintf("t4.txt=\"%s\"",Tx_Data);	
			YunTai_ReSet();
			YunTai_Tracking_PID(&target_pos,&YunTai_1);
			Get_YunTai_Position();
			cnt = 0;
			cnt1 = 0;
			cnt2 = 0;
			finsh = 0;
		}
		else if(Cmd1 == 0x02){
			strcpy(Tx_Data,"Runing Disable");
			TJCPrintf("t4.txt=\"%s\"",Tx_Data);	
			YunTai_Disable();		
		}
		else if(Cmd1 == 0x11){
			strcpy(Tx_Data,"Runing Stop");
			TJCPrintf("t4.txt=\"%s\"",Tx_Data);	
			Select_Mode = 0;
			Start_State = 0;
			pid_traj.M1 = 0;
			pid_traj.M2 = 0;
			ControlSpeed(3,0);		
			ControlSpeed(4,0);
			uint8_t temp1[3] = {0x0a,0x03,0x0b};
			HAL_UART_Transmit(&huart3,temp1,3,0xffff);			
		}
		Cmd1 = Packet_Parsing();
		Get_YunTai_Position();
		ControlSpeed(4,pid_traj.M2);
		ControlSpeed(3,pid_traj.M1);		
				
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
int16_t temp[7],temp1[7];
void Data_Handle(void){

		temp[1] = (((int16_t)Uart3_Rx_Buff[1]<<8) | Uart3_Rx_Buff[2]);
		temp[2] = (((int16_t)Uart3_Rx_Buff[13]<<8) | Uart3_Rx_Buff[14]);
		temp[3] = (((int16_t)Uart3_Rx_Buff[9]<<8) | Uart3_Rx_Buff[10]);
		temp[4] = (((int16_t)Uart3_Rx_Buff[5]<<8) | Uart3_Rx_Buff[6]);
		temp[5] = (((int16_t)Uart3_Rx_Buff[1]<<8) | Uart3_Rx_Buff[2]);
	
		temp1[1] = (((int16_t)Uart3_Rx_Buff[3]<<8) | Uart3_Rx_Buff[4]);
		temp1[2] = (((int16_t)Uart3_Rx_Buff[15]<<8) | Uart3_Rx_Buff[16]);
		temp1[3] = (((int16_t)Uart3_Rx_Buff[11]<<8) | Uart3_Rx_Buff[12]);
		temp1[4] = (((int16_t)Uart3_Rx_Buff[7]<<8) | Uart3_Rx_Buff[8]);
		temp1[5] = (((int16_t)Uart3_Rx_Buff[3]<<8) | Uart3_Rx_Buff[4]);
	
		if((temp[1]+temp[3])/2 <= 150)
		{
			if((temp1[1]+temp1[3])/2 <= 145)
			{
				//左上角参数
				BiLi_X = -0.09366;
				BiLi_Y = -0.08866;
				Cen_X = 154;
				Cen_Y = 150;				
			}
			else
			{
				//左下角参数
//				BiLi_X = -0.08866;
//				BiLi_Y =	-0.09166;
//				Cen_X  = 157;
//				Cen_Y  = 143;		
				BiLi_X = -0.08866;
				BiLi_Y =	-0.09166;
				Cen_X  = 155;
				Cen_Y  = 143;					
			}
		}
		else if((temp[1]+temp[3])/2 > 150)
		{
			if((temp1[1]+temp1[3])/2 <= 145)
			{
				//右上角参数
				BiLi_X = -0.09366;
				BiLi_Y	= -0.08866;
				Cen_X  = 150;
				Cen_Y  = 148;				
			}
			else
			{
				//右下角的参数
				BiLi_X = -0.09066;
				BiLi_Y = -0.09066;
				Cen_X  = 150;
				Cen_Y  = 140;				
			}
		}
		if((temp[1]+temp[3])/2 <= 180 && (temp[1]+temp[3])/2 >= 150 && (temp1[1]+temp1[3])/2 >= 115 && (temp1[1]+temp1[3])/2 <= 175)
		{
			//中心右区域参数
				BiLi_X = -0.09066;
				BiLi_Y = -0.09066;
				Cen_X  = 148;
				Cen_Y  = 144;						
		}
		else if((temp[1]+temp[3])/2 >= 120 && (temp[1]+temp[3])/2 <= 150 && (temp1[1]+temp1[3])/2 >= 115 && (temp1[1]+temp1[3])/2 <= 175)
		{
			//中心左区域参数
				BiLi_X = -0.09066;
				BiLi_Y = -0.09066;
				Cen_X  = 152;
				Cen_Y  = 144;					
		}
		YunTai_yaw2[1] = (float)(temp[1] - Cen_X)*BiLi_X;
		YunTai_yaw2[2] = (float)(temp[2] - Cen_X)*BiLi_X;
		YunTai_yaw2[3] = (float)(temp[3] - Cen_X)*BiLi_X;
		YunTai_yaw2[4] = (float)(temp[4] - Cen_X)*BiLi_X;
		YunTai_yaw2[5] = (float)(temp[5] - Cen_X)*BiLi_X;
		YunTai_pitch2[1] = (float)(temp1[1]- Cen_Y)*BiLi_Y;
		YunTai_pitch2[2] = (float)(temp1[2]- Cen_Y)*BiLi_Y;
		YunTai_pitch2[3] = (float)(temp1[3]- Cen_Y)*BiLi_Y;
		YunTai_pitch2[4] = (float)(temp1[4]- Cen_Y)*BiLi_Y;
		YunTai_pitch2[5] = (float)(temp1[5]- Cen_Y)*BiLi_Y;
}
uint8_t finsh = 0;
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart1)
	{
		memcpy(Tx_Pack_RS485.Rx_Pack,Uart1_Rx_Buff,sizeof(Uart1_Rx_Buff));
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,Uart1_Rx_Buff, 6);	
	}
	else if(huart == &huart3)
	{
		Data_Handle();
		finsh =1;
		HAL_UARTEx_ReceiveToIdle_DMA(&huart3,Uart3_Rx_Buff, 22);	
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
