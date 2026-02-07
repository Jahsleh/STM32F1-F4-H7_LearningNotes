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
#include "adc.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include"stdio.h"
#include"stdint.h"
#include"my_pid.h"
#include"oled.h"
#include<string.h>
#include"driver_icm20602.h"
#include"car_control.h"
#include"tcs34725.h"
#include"mpu9250.h"
#include"math.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
static MPU9250_Date GetDate;
static MPU9250_Date OffSet_Acc;
static MPU9250_Date OffSet_Gyro;
static MPU9250_Date OffSet_Meg;
MPU9250_Date Real_Acc;
MPU9250_Date Real_Gyro;
MPU9250_Date Real_Meg;
MPU9250_Date Acc_Angle;
MPU9250_Date Gyro_Angle;
MPU9250_Date Meg_Angle;
MPU9250_Date Angle;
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
float output1 = 0,output2 = 0,speedA,speedB;
int out_shumeipai[4] = {0}, v_pwm = 0,recive_openmv = 0;
COLOR_RGBC* RGB;
COLOR_HSL* HSL;
uint8_t aRxBuffer = 0;			//接收中断缓冲
uint8_t Uart1_Rx_Cnt = 0;		//接收缓冲计数
uint8_t Uart1_RxBuff[256];		//接收缓冲
uint8_t	cAlmStr[] = "数据溢出(大于256)\r\n";

static int cnt_inttrupt = 0;
static int number_wait = 0;
uint8_t bRxBuffer = 0;			//接收中断缓冲
uint8_t Uart3_Rx_Cnt = 0;		//接收缓冲计数
uint8_t Uart3_RxBuff[256];		//接收缓冲
int date_array[4] = {0};

void Get_Angle(void)
{
		MPU9250_GetData(GetDate.AccData,GetDate.MagData,GetDate.GyroDate);		//获取IMU原始数据
		
		Real_Acc.X = ((float)GetDate.AccData[0] - OffSet_Acc.X) * Acc_Gain * G;   //真实加速度
		Real_Acc.Y = ((float)GetDate.AccData[1] - OffSet_Acc.Y) * Acc_Gain * G;		
		Real_Acc.Z = ((float)GetDate.AccData[2] - OffSet_Acc.Z) * Acc_Gain * G;			
		Acc_Angle.X = atan((Real_Acc.X / sqrt(Real_Acc.Y * Real_Acc.Y + Real_Acc.Z * Real_Acc.Z)))*RAD_TO_ANGLE;		//方向余弦矩阵算出来的公式
		Acc_Angle.Y = atan((Real_Acc.Y / sqrt(Real_Acc.X * Real_Acc.X + Real_Acc.Z * Real_Acc.Z)))*RAD_TO_ANGLE;			
/*
		加速度计算角度这样计算也可以，但是个人觉得上面的计算比较好一点，还可以求出真实加速度
		Real_Acc.X = ((float)GetDate.AccData[0] - OffSet_Acc.X) * Acc_Gain;
		Real_Acc.Y = ((float)GetDate.AccData[1] - OffSet_Acc.Y) * Acc_Gain;		
		Real_Acc.Z = ((float)GetDate.AccData[2] - OffSet_Acc.Z) * Acc_Gain;		
    Acc_Angle.X = asin(-Real_Acc.X)*RED_TO_ANGLE;		//方向余弦，跟上面的公式等价的
    Acc_Angle.Z = ((atan(sqrt(Real_Acc.Y*Real_Acc.Y+Real_Acc.X*Real_Acc.X) / Real_Acc.Z))*1800/3.1416)/10.0;  
		//因为重力垂直于Z轴所以无法用加速度计算出来，要用磁力计计算	
*/		
		Real_Gyro.X = ((float)GetDate.GyroDate[0] - Real_Gyro.X) * Gyro_Gr;   //真实角速度
		Real_Gyro.Y = ((float)GetDate.GyroDate[1] - Real_Gyro.Y) * Gyro_Gr;
		Real_Gyro.Z = ((float)GetDate.GyroDate[2] - Real_Gyro.Z) * Gyro_Gr;
		
		Angle.X = K1 * Acc_Angle.X + (1-K1) * (Angle.last_X +  Real_Gyro.Y * T1);   //互补滤波，后面的是陀螺仪角速度的积分
		Angle.Y = K1 * Acc_Angle.Y + (1-K1) * (Angle.last_Y +  Real_Gyro.X * T1);
		Angle.last_X = Angle.X;     //上一次的角度值
		Angle.last_Y = Angle.Y;

		OffSet_Meg.X = (GetDate.MagData[0] * Meg_Gain) - MagOffset_x;    //磁力计原始数据减去零飘
		OffSet_Meg.Y = (GetDate.MagData[1] * Meg_Gain) - MagOffset_y;
		OffSet_Meg.Z = (GetDate.MagData[2] * Meg_Gain) - MagOffset_z;	
 
		Real_Meg.X = offset_app_0*OffSet_Meg.X + offset_app_1*OffSet_Meg.Y + offset_app_2*OffSet_Meg.Z;     //磁力计椭球拟合
		Real_Meg.Y = offset_app_1*OffSet_Meg.X + offset_app_3*OffSet_Meg.Y + offset_app_4*OffSet_Meg.Z;
		Real_Meg.Z = offset_app_2*OffSet_Meg.X + offset_app_4*OffSet_Meg.Y + offset_app_5*OffSet_Meg.Z;	
    Angle.Z = atan(Real_Meg.Y/Real_Meg.X)*RAD_TO_ANGLE;		 //直接用磁力计x，y轴数据算出航向角，听说只在水平面有用

//		Meg_Angle.X = asin(-Real_Acc.X/G);    //本来是通过磁力计算出角度值，再用陀螺仪的角度值求出航向角的全姿态，但是噪声太大，所以放弃了
//		Meg_Angle.Y = atan(Real_Acc.Y/Real_Acc.Z); 
//		Meg_Angle.Z = atan((Real_Meg.Y*cos(Angle.Y)-Real_Meg.Z*sin(Angle.Y))/(Real_Meg.X*cos(Angle.X)\
//		+Real_Meg.Y*sin(Angle.X)*cos(Angle.Y)+Real_Meg.Z*sin(Angle.X)*cos(Angle.Y)))*RAD_TO_ANGLE;
		Angle.Z = Angle.Z * K_L_FILTER + (1-K_L_FILTER)*Meg_Angle.last_Z;    //航向角通过低通滤波器输出，因为抖动的太大
		Meg_Angle.last_Z = Angle.Z;
		printf("%f,%f,%f\n",Angle.X,Angle.Y,Angle.Z);
		
		HAL_Delay(5);	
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
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_USART3_UART_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */
	OLED_Init();
  OLED_CLS();	
	OffSet_Acc.cnt = -1;   //修补零飘用的，在OffSet_Date函数里面要用
//  MPU9250_Init();  //初始化
//	printf("初始化成功！\n");
	Angle.last_X = 0,Angle.last_Y = 0;   //互补滤波记上一次角度变量用的
	Meg_Angle.last_Z = 0;   //低通滤波器记上一次角度变量用的
//	OffSet_Date(&OffSet_Acc,&OffSet_Gyro,&OffSet_Meg,&GetDate);  //校准加速度计，陀螺仪，以及磁力计		
//  resive_number_waite();
//	wait_zhuanghuo();
  System_init();
//	OLED_ShowStr(20,3,"hello",2);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
//    TCS34725_Enable();		
//	  TCS34725_Init();  	
//		TCS34725_GetRawData(RGB);
//		printf("%d   %d   %d   %d\n",RGB->c,RGB->r,RGB->g,RGB->b);
//		RGBtoHSL(RGB,HSL);
//		printf("%d   %d   %d\n",HSL->h,HSL->s,HSL->l);			
//		HAL_Delay(240);
//		Get_Angle();
//		wait_xiehuo();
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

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
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
//void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
//{
//		short captureA = 0,directionA = 0,counterA = 0;
//		float captureB = 0,directionB = 0,counterB = 0;		
//  directionA = my_filter(__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim2));
//	directionB = my_filter(__HAL_TIM_IS_TIM_COUNTING_DOWN(&htim3));
//  if(htim == (&htim2))counterA++;
//	if(htim == (&htim3))counterB++;
//	if(htim == (&htim4))
//	{
//		if(directionA == 1) 
//		{
//      captureA = 65535 * counterA - __HAL_TIM_GET_COUNTER(&htim2) + 1;				
//		}
//		else if(directionA == 0)
//		{
//			captureA = 65535 * counterA + __HAL_TIM_GET_COUNTER(&htim2);
//		}
//		if(directionB == 1) 
//		{
//      captureB = 65535 * counterB - __HAL_TIM_GET_COUNTER(&htim3) + 1;				
//		}
//		else if(directionB == 0)
//		{
//	  	captureB = 65535 * counterB + __HAL_TIM_GET_COUNTER(&htim3);
//		}		
////		v_pwm = Velocity(captureA/4,captureB/4);
////		Set_Pwm_go(v_pwm,v_pwm);
//		speedA = captureA / 4.0;
//		speedB = captureB / 4.0;
////		OLED_ShowDecimal(10,0,captureA,16);
////		OLED_ShowDecimal(90,0,directionA,16);
////		OLED_ShowDecimal(10,2,captureB,16);
////		OLED_ShowDecimal(90,2,directionB,16);			
////		printf("A轮编码器计数：%d  A轮速度为：%f  A轮方向为：%f\n",captureA,speedA,directionA);
////		printf("B轮编码器计数：%d  B轮速度为：%f  B轮方向为：%f\n",captureB,speedB,directionB);
//		__HAL_TIM_SET_COUNTER(&htim2,0);		
//		__HAL_TIM_SET_COUNTER(&htim3,0);	
//	}
//}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
/* Prevent unused argument(s) compilation warning */
UNUSED(huart);
/* NOTE: This function Should not be modified, when the callback is needed,
the HAL_UART_TxCpltCallback could be implemented in the user file
*/
	if(huart == &huart1)
	{
		Uart1_RxBuff[Uart1_Rx_Cnt++] = aRxBuffer; //接收数据转存
		if(Uart1_RxBuff[Uart1_Rx_Cnt-1] == 0x0A) //判断结束位
		{
			  for(int cnt = 0;cnt < (Uart1_Rx_Cnt-1);cnt++)
			  {
				  out_shumeipai[cnt]= (Uart1_RxBuff[cnt]%48);
					OLED_ShowDecimal(20,3,out_shumeipai[cnt],16);	
				}
//				go_to_Phamacy(out_shumeipai);
				memset(out_shumeipai,0x00,sizeof(out_shumeipai));
				Uart1_Rx_Cnt= 0;
				memset(Uart1_RxBuff,0x00,sizeof(Uart1_RxBuff)); //清空数组
		}
		HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1); //再开启接收中断
	}
	else if(huart == &huart3)
	{
		Uart3_RxBuff[Uart3_Rx_Cnt++] = bRxBuffer; //接收数据转存
		if(Uart3_RxBuff[Uart3_Rx_Cnt-1] == 0x0A ) //判断结束位
		{
			if(Uart3_RxBuff[0] == 45)
			{
			  for(int cnt = 1;cnt < (Uart3_Rx_Cnt-1);cnt++)
			  {
					recive_openmv *= 10;	
				  recive_openmv += (Uart3_RxBuff[cnt]%48);
			  }
				recive_openmv =-(recive_openmv);
		  }
		  else
			{
			  for(int cnt = 0;cnt <(Uart3_Rx_Cnt-1);cnt++)
			  {
					recive_openmv *= 10;	
				  recive_openmv += (Uart3_RxBuff[cnt]%48);
				}	
			}
		recive_openmv = my_filter(recive_openmv);	
	
		if(recive_openmv <= 100 && recive_openmv > -100){	
		OLED_ShowDecimal(20,6,recive_openmv,16);	
		if(recive_openmv == -99){	
		OLED_ShowDecimal(20,1,-1,16);	
		to_turn_to(1);recive_openmv = 0;
		}
//		if(recive_openmv == -100){
//			Motor_stop(); recive_openmv = 0;
//		}
		if(recive_openmv < 70 && recive_openmv > -70)
		{
		OLED_ShowDecimal(20,1,0,16);
		output1 = PID_realize(recive_openmv,-15);
		output2 = PID_realize(recive_openmv,-15);
		Set_Pwm_go(output1,output2);
		}
	}
		recive_openmv = 0;	
		Uart3_Rx_Cnt = 0;
		memset(Uart3_RxBuff,0x00,sizeof(Uart3_RxBuff)); //清空数组
	}
	HAL_UART_Receive_IT(&huart3, (uint8_t *)&bRxBuffer, 1); //再开启接收中断		
	}
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
	
	if(GPIO_Pin == EXTI4_IRQn)
	{
		Motor_stop();
	}
}
//void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
//{
//	if(HAL_ADC_GetValue(&hadc1)<3100 && HAL_ADC_GetValue(&hadc1)>2800)
//	{
//			HAL_GPIO_TogglePin(GPIOA,GPIO_PIN_3);
//			printf("%d",HAL_ADC_GetValue(&hadc1));			
//	}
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
