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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include "Matrix_init.h"
#include "Step_Motor_Com.h"
#include "Chassis_Control.h"
#include "GetData.h"
#include "Matrix_hub.h"
#include "CeJu_TOF400F.h"
#include "Filter.h"
#include "Robot_ARM_Control.h"
#include "Commu_Location.h"
//#include "wit_c_sdk.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
uint8_t aRxBuffer = 0;			//接收中断缓冲
uint8_t Uart1_Rx_Cnt = 0;		//接收缓冲计数
volatile uint8_t Rx_Pack[6];
extern Step_Motor_Rx Uart1_Rx;
Target_Locate Cordinat;

uint8_t temp;
extern uint16_t Time;
extern uint8_t ucRxFinish;
extern uint8_t ucCnt,ucLen;
extern uint8_t ucRxData[100];

extern uint8_t cmd_id;
extern uint8_t Uart_Motor_ID;
extern int32_t W1,W2,W3,W4;
extern Step_Motor_Pos_RX Rx_Pack_Pos;
extern Fk_Speed Chassis;
Target Param;
Input* Wheel_Input;
extern Fk_Odom Chassis_Odom;
extern ARM_Joint Robotic_Arm_Param;

uint8_t Buff[100];
extern struct Acc acc1;
extern struct Ang ang1;
extern struct Mag mag1;
extern struct AngVel angvel1;
struct Ang angle;
struct Acc acclimeter;
struct Acc Position;
Kalman *Get_Kalman_x,*Get_Kalman_y;
Yaw_Param Yaw;
extern float Angle_Cali[3];
extern float Accilimeter_Cali[2];

uint8_t uart5,uart5_cnt = 0,uart5_buff[5];
extern uint8_t BanYun_ShunXu[6];

uint8_t s_buff[4],value[2];
uint8_t hello[3] = {0x0a,0x01,0x0b};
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
int Speed_flag = 0;
uint8_t uart3,uart3_buff[14],uart3_cnt = 0;
uint8_t Cord_X[5],Cord_Y[5],Cord_Yaw[5];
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
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM6_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_USART6_UART_Init();
  MX_SPI1_Init();
  /* USER CODE BEGIN 2 */
	HAL_Delay(1000);
	Kalman_Init();
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1,(uint8_t*)Rx_Pack, 6);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart2,Buff,sizeof(Buff));
	HAL_UART_Receive_IT(&huart3,uart3_buff,14);
	HAL_UART_Receive_IT(&huart4,&temp,1);
	HAL_UART_Receive_IT(&huart5, (uint8_t*)&uart5, 1);
	HAL_UARTEx_ReceiveToIdle_DMA(&huart6,s_buff,4);
	HAL_TIM_Base_Start_IT(&htim6);
	UnlockAcc();
	StartSetAcc();
	StopSetAcc();
	HAL_Delay(2000);
	Angle_JiaoZhun();
	Accilimeter_JiaoZhun();

	for(int i = 0;i<2000;i++)
	{
		DataChange();
		angle.X_angle = ang1.X_angle - Angle_Cali[0];
		angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
		angle.Z_angle = ang1.Z_angle - Angle_Cali[2];

		Filter_Acc_();
		if(Speed_flag == 1)
		{
			Get_Chassis_FK_Speed();
			Speed_flag = 0;
		}	
		HAL_Delay(1);
	}	
	Param.X_Pos = 0;
	Param.X_Vel = 0;
	Param.Y_Pos = 0;
	Param.Y_Vel = 0;
	Param.Yaw = 0;
	Param.Yaw_Vel = 0;	
	Cordinat.X = 15;
	Cordinat.Y = 0;
	Cordinat.Z = -5;		
	HAL_UART_Transmit_DMA(&huart6,hello,sizeof(hello));	
	printf("初始化完毕！\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	Send_Cordinat(&Cordinat);
//	GetInfrareData();
	DataChange();
//	Filter_Angle_();
	angle.X_angle = ang1.X_angle - Angle_Cali[0];
	angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
	angle.Z_angle = ang1.Z_angle - Angle_Cali[2];
	
	Filter_Acc_();
	if(Speed_flag == 1)
	{
		Get_Chassis_FK_Speed();
//		printf("%f,%f\n",Chassis.Y_Speed,acclimeter.Y_acc);	//FK解算速度
//		printf("%f,%f\n",Chassis.X_Speed,acclimeter.X_acc);//IMU加速度	
//		printf("卡尔曼last____x:%f,%f %f\n",Get_Kalman_x->position,Get_Kalman_x->vel,Get_Kalman_x->acc);
//		printf("%f,%f\n",Chassis.Y_Speed,acclimeter.Y_acc);	
//		printf("%f,%f\n",Chassis.X_Speed,acclimeter.X_acc);	
//		printf("IMU加速度:%f,%f,%f\n",(acclimeter.X_acc),(acclimeter.Y_acc),(acclimeter.Z_acc));
//		printf("%f,%f\n",acclimeter.X_acc,acclimeter.Y_acc);
		Get_Kalman_x = Kalman_Control_x(Chassis.X_Speed,acclimeter.X_acc);
		Get_Kalman_y = Kalman_Control_y(Chassis.Y_Speed,acclimeter.Y_acc);			
//		Get_Kalman_x->position = Chassis_Odom.X_;
//		Get_Kalman_y->position = Chassis_Odom.Y_;
		Speed_flag = 0;
	}	
	Yaw.Yaw_angle = angle.Z_angle;
	Yaw.Yaw_angvel = angvel1.Z_angvel;
//	printf("输入的目标位姿:%f,%f,%f\n",Param.X_Pos,Param.Y_Pos,Param.Yaw);
	
	Wheel_Input = LQR_Controller(Get_Kalman_x,Get_Kalman_y,&Yaw,&Param);			
	W1 = Wheel_Input->V1,W2 = Wheel_Input->V2,W3 = Wheel_Input->V3,W4 = Wheel_Input->V4;
//	printf("LQR输入的速度：%d,%d,%d,%d\n",W1,W2,W3,W4);
	Step_Motor_Speed_Control(0xe0,W1);
	Step_Motor_Speed_Control(0xe1,W2);
	Step_Motor_Speed_Control(0xe2,W3);
	Step_Motor_Speed_Control(0xe3,W4);
	
//	if(flag == 0)
//	{
//		W1 = 0,W2 = 0,W3 = 0,W4 = 0;
//		Step_Motor_Speed_Control(0xe0,W1);
//		Step_Motor_Speed_Control(0xe1,W2);
//		Step_Motor_Speed_Control(0xe2,W3);
//		Step_Motor_Speed_Control(0xe3,W4);
//	}
//	else if(flag == 1)
//	{
//		W1 = -20,W2 = 20,W3 = 20,W4 = -20;
//		Step_Motor_Speed_Control(0xe0,W1);
//		Step_Motor_Speed_Control(0xe1,W2);
//		Step_Motor_Speed_Control(0xe2,W3);
//		Step_Motor_Speed_Control(0xe3,W4);		
//	}
//	else if(flag == 2)
//	{
//		printf("执行速度！\n");
//		W1 = -20,W2 = -20,W3 = 20,W4 = 20;
//		Step_Motor_Speed_Control(0xe0,W1);
//		Step_Motor_Speed_Control(0xe1,W2);
//		Step_Motor_Speed_Control(0xe2,W3);
//		Step_Motor_Speed_Control(0xe3,W4);			
//	}
	
// 	printf("卡尔曼位置:%f,%f\n",Get_Kalman_x->position,Get_Kalman_y->position);
//	printf("卡尔曼速度:%f,%f\n",Get_Kalman_x->vel,Get_Kalman_y->vel);
//	printf("IMU加速度:%f,%f,%f\n",(acclimeter.X_acc),(acclimeter.Y_acc),(acclimeter.Z_acc));
//	printf("IMU角速度：%f,%f,%f\n",angvel1.X_angvel,angvel1.Y_angvel,angvel1.Z_angvel);
//	printf("IMU角度:%f,%f,%f\n",angle.X_angle,angle.Y_angle,angle.Z_angle);
//	printf("逆运动学解算速度%f,%f,%f\n",Chassis.X_Speed,Chassis.Y_Speed,Chassis.Omega);	
//	printf("%f,%f\n",(Chassis.X_Speed),(acc1.X_acc));
//	read_cmd_test_main();		

	HAL_Delay(2);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  __HAL_RCC_SYSCFG_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_2;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if(huart == &huart1)
	{
//		printf("DMA接受：%d,%d,%d,%d,%d,%d\n",Rx_Pack[0],Rx_Pack[1],Rx_Pack[2],Rx_Pack[3],Rx_Pack[4],Rx_Pack[5]);
		if(((Rx_Pack[0]+Rx_Pack[1]+Rx_Pack[2]+Rx_Pack[3]+Rx_Pack[4])&0xff) == Rx_Pack[5])
		{
			memcpy(Uart1_Rx.Encoder,(uint8_t*)Rx_Pack,6);
		}
		else if(Rx_Pack[0]==0xe4 || Rx_Pack[0]==0xe5)
		{
			memcpy(Uart1_Rx.Pos_State,(uint8_t*)Rx_Pack,3);
		}		
		else if(Rx_Pack[0]==0xe0 || Rx_Pack[0]==0xe1 || Rx_Pack[0]==0xe2 || Rx_Pack[0]==0xe3)
		{
			memcpy(Uart1_Rx.Speed_State,(uint8_t*)Rx_Pack,3);
		}
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1,(uint8_t *)Rx_Pack,6);
	}
	if (huart == &huart2){
		HAL_UARTEx_ReceiveToIdle_DMA(&huart2,Buff,sizeof(Buff));
	}		
	if(huart == &huart6)
	{
		printf("x = %d,y = %d\r\n",s_buff[1],s_buff[2]);
		HAL_UARTEx_ReceiveToIdle_DMA(&huart6,s_buff, 4);		
	}
}
unsigned int uiData;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	if(huart == &huart3)
	{
		Cord_X[0] = uart3_buff[0];
		Cord_X[1] = uart3_buff[1];
		Cord_X[2] = uart3_buff[2];
		Cord_X[3] = uart3_buff[3];
		Cord_X[4] = '\0';
		Cord_Y[0] = uart3_buff[5];
		Cord_Y[1] = uart3_buff[6];
		Cord_Y[2] = uart3_buff[7];
		Cord_Y[3] = uart3_buff[8];
		Cord_Y[4] = '\0';
		Cord_Yaw[0] = uart3_buff[10];
		Cord_Yaw[1] = uart3_buff[11];
		Cord_Yaw[2] = uart3_buff[12];
		Cord_Yaw[3] = uart3_buff[13];
		Cord_Yaw[4] = '\0';
		printf("%f,%f,%f\n",atof((char*)&Cord_X),atof((char*)&Cord_Y),atof((char*)&Cord_Yaw));
//		Cordinat.X = atof((char*)&Cord_X);
//		Cordinat.Y = 0;
//		Cordinat.Z = atof((char*)&Cord_Yaw);				
		Param.X_Pos = atof((char*)&Cord_X);
		Param.Y_Pos = atof((char*)&Cord_Y);
		Param.Yaw = atof((char*)&Cord_Yaw);
		memset(uart3_buff,0x00,14);
		memset(Cord_X,0x00,4);
		memset(Cord_Y,0x00,4);
		memset(Cord_Yaw,0x00,4);
		HAL_UART_Receive_IT(&huart3,uart3_buff,14);
	}
	if(huart == &huart4)
		{
		uint16_t C=0;

		if(ucCnt==0){
			ucRxData[ucCnt]=temp;
			ucCnt++;
		}
		else if((ucCnt==1)&(temp==0x03)){
			ucRxData[ucCnt]=temp;
			ucCnt++;
		}
		else if(ucCnt==2){
			ucRxData[ucCnt]=temp;
			ucCnt++;
			ucLen=ucRxData[2];
		}
		else if((ucCnt>2)&(ucCnt<=(ucLen+4))){
			ucRxData[ucCnt]=temp;
			ucCnt++;
		}
		if(ucCnt==(ucLen+5)){
			C=ModbusCRC(ucRxData,ucLen+3);

			if(C==((ucRxData[ucLen+3]<<8)|ucRxData[ucLen+4])){
				uiData=ucRxData[3]<<8|ucRxData[4];
//				printf("Sensor %d Data:%d\n",ucRxData[0],uiData);
				ucRxFinish=1;
				ucCnt=0;
				ucLen=0;
			}
			else{
				ucCnt=0;ucLen=0;
			}
		}
		HAL_UART_Receive_IT(&huart4,&temp,1);
	}
	
	if(huart == &huart5)
		{
		uart5_buff[uart5_cnt] = uart5;
		if(uart5_buff[0] == 0x01)
		{
			uart5_cnt++;
		}
		if(uart5_buff[4] == 0x02)
		{
			uint32_t erweima = ((uint32_t)uart5_buff[1]<<16) + ((uint16_t)uart5_buff[2]<<8) + uart5_buff[3];
			printf("二维码数据：%d\n",erweima);
			BanYun_ShunXu[0] = erweima/100000%10;
			BanYun_ShunXu[1] = erweima/10000%10;
			BanYun_ShunXu[2] = erweima/1000%10;
			BanYun_ShunXu[3] = erweima/100%10;
			BanYun_ShunXu[4] = erweima/10%10;
			BanYun_ShunXu[5] = erweima/1%10;
			uart5_cnt = 0;
		}
		HAL_UART_Receive_IT(&huart5, (uint8_t *)&uart5, 1);
	}	
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
	if(htim == &htim6)
	{
		Speed_flag = 1;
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
