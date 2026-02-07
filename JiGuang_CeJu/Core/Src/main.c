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
#include "adc.h"
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "myus.h"
#include "stdio.h"
#include "Servo_Control.h"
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

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint16_t ADC_Conv_Vlaue[4];
float ADC_Sum[4],ADC_Zero[4],ADC_Time[4],ADC_Real_value[4];
uint16_t ADC_value;
float Real_value;
extern uint8_t aRxBuffer,bRxBuffer,cRxBuffer;
extern Microphon_Data Micro_RX;
extern Usart2_RX Micro2_buf;

static double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
{
   double R = MeasureNoise_R;
   double Q = ProcessNiose_Q;
   static double x_last;
   double x_mid = x_last;
   double x_now;
   static double p_last;
   double p_mid ;
   double p_now;
   double kg;        

   x_mid=x_last; //x_last=x(k-1|k-1),x_mid=x(k|k-1)
   p_mid=p_last+Q; //p_mid=p(k|k-1),p_last=p(k-1|k-1),Q=噪声
   kg=p_mid/(p_mid+R); //kg为kalman filter，R为噪声
   x_now=x_mid+kg*(ResrcData-x_mid);//估计出的最优值
                
   p_now=(1-kg)*p_mid;//最优值对应的covariance       
   p_last = p_now; //更新covariance值
   x_last = x_now; //更新系统状态值
   return x_now;                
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
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
	HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1); //开启接收中断	
	HAL_UART_Receive_IT(&huart2, (uint8_t *)&cRxBuffer, 1); //开启接收中断	
	HAL_UART_Receive_IT(&huart3, (uint8_t *)&bRxBuffer, 1); //开启接收中断	
	HMISendstart();	
	HAL_TIM_PWM_Start(&htim2,JiGuabfbi_Servo);
	HAL_TIM_PWM_Start(&htim2,Pitch_Servo);
	HAL_TIM_PWM_Start(&htim2,Yaw_Servo);
	__HAL_TIM_SetCompare(&htim2, JiGuabfbi_Servo, JiGuabfbi_OFF);
	__HAL_TIM_SetCompare(&htim2, Pitch_Servo, 1500);
	__HAL_TIM_SetCompare(&htim2, Yaw_Servo, 1500);
	HAL_ADC_Start_DMA(&hadc1,(uint32_t *)ADC_Conv_Vlaue,4);
//	for(int i=0;i<100;i++)
//	{
//		for(int i=0;i<4;i++)
//		{
//			ADC_Conv_Vlaue[i] = KalmanFilter_x_acc(ADC_Conv_Vlaue[i],KALMAN_Q,KALMAN_R);
//			ADC_Sum[i] += (float)ADC_Conv_Vlaue[i]/4096.0*3.3;
//		}	
//	}
//	for(int i=0;i<4;i++)
//	{
//		ADC_Zero[i] = ADC_Sum[i]/100.0;
//		printf("%f,",ADC_Zero[i]);  //0.907290,0.905155,0.899741,0.911246,
//	}		
	ADC_Zero[0] = 0.907290,ADC_Zero[1] = 0.907290,ADC_Zero[2] = 0.911246,ADC_Zero[3] = 0.911246;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//		__HAL_TIM_SetCompare(&htim2, JiGuabfbi_Servo, JiGuabfbi_OFF);
		Picture_HMI_Show(Micro_RX.Real_Angle);
		for(int i=0;i<4;i++)
		{
			ADC_Conv_Vlaue[i] = KalmanFilter_x_acc(ADC_Conv_Vlaue[i],KALMAN_Q,KALMAN_R);
		}
		ADC_Real_value[0] = (float)(ADC_Conv_Vlaue[0]/4096.0*3.3-ADC_Zero[0]);
		ADC_Real_value[0] = ADC_Real_value[0]<0?0:ADC_Real_value[0];
		ADC_Real_value[1] = (float)(ADC_Conv_Vlaue[1]/4096.0*3.3-ADC_Zero[1]);
		ADC_Real_value[1] = ADC_Real_value[1]<0?0:ADC_Real_value[1];
		ADC_Real_value[2] = (float)(ADC_Conv_Vlaue[2]/4096.0*3.3-ADC_Zero[2]);
		ADC_Real_value[2] = ADC_Real_value[2]<0?0:ADC_Real_value[2];
		ADC_Real_value[3] = (float)(ADC_Conv_Vlaue[3]/4096.0*3.3-ADC_Zero[3]);
		ADC_Real_value[3] = ADC_Real_value[3]<0?0:ADC_Real_value[3];
		
//		ADC_Time[0] = ADC_Real_value[0] -  ADC_Real_value[3];
//		printf("时间差是：%f\n",ADC_Time[0]);
//		printf("%.3f,%.3f,%.3f,%.3f\n",ADC_Real_value[0],ADC_Real_value[1],ADC_Real_value[2],ADC_Real_value[3]);
//		printf("%d\n",Micro2_buf.Angle);
//		printf("%d,%d,%d\n",Micro_RX.Usart1_Rx[0],Micro_RX.Usart1_Rx[2],Micro_RX.Usart1_Rx[1]);
//		printf("%d  %d\n",Micro_RX.Micro_Angle,Micro_RX.Real_Angle);
//		printf("-----------------------------------------------------\n");

		Yaw_Servo_Control(Micro_RX.Real_Angle);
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
//void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
//{
//	ADC_value = HAL_ADC_GetValue(&hadc1);
//	Real_value=(double)(ADC_value)/4096*3.3;//计算实际电压值4096=2^12
//	HAL_ADC_Start_IT(&hadc1);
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
