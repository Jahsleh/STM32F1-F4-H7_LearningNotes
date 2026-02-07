#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"
#include "GetData.h"

#define CLK 168000000
#define Pre 168-1
#define MStep 16
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;
extern uint8_t Uart1_Rx_Buff[6];
extern struct Ang angle;

Step_Motor Tx_Pack_RS485;
YunTai YunTai_1;
Trans_Param Odem;
PID_ pid_traj;

/*
int speed = 3500,speed_flag = 0,count = -1;

		speed += count;
		if(speed < 100 && speed_flag == 0) 
		{
			speed_flag = 1;
			count = 1;
		}
		else if(speed > 3500 && speed_flag == 1)
		{
			speed_flag = 0;
			count = -1;
		}
*/

int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>1000?Tr=1000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>1000?Tr=1000:Tr;
		Tr = -Tr;
	}
	
	return Tr;
}

int Get_Pos_Instruction_Excution(void)
{
	while(1)
	{
		HAL_Delay(1);
//		printf("%d,%d,%d,%d,%d,%d\n",Tx_Pack_RS485.Rx_Pack[0],Tx_Pack_RS485.Rx_Pack[1],Tx_Pack_RS485.Rx_Pack[2],Tx_Pack_RS485.Rx_Pack[3],Tx_Pack_RS485.Rx_Pack[4],Tx_Pack_RS485.Rx_Pack[5]);		
		if(Tx_Pack_RS485.Rx_Pack[5] == 0x6B)
		{
			if(Tx_Pack_RS485.Rx_Pack[0] == 0x01)
			{
				Tx_Pack_RS485.Motor_Pos[0] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}		
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x02)
			{
				Tx_Pack_RS485.Motor_Pos[1] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x03)
			{
				Tx_Pack_RS485.Motor_Pos[2] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x04)
			{
				Tx_Pack_RS485.Motor_Pos[3] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x05)
			{
				Tx_Pack_RS485.Motor_Pos[4] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x06)
			{
				Tx_Pack_RS485.Motor_Pos[5] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}				
			Tx_Pack_RS485.Motor_ID = Tx_Pack_RS485.Rx_Pack[0];
			Tx_Pack_RS485.Motor_State = 0x01;
			memset(Tx_Pack_RS485.Rx_Pack,0x00,6); //清空数组
			return HAL_OK;
		}
	}
}

int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC,uint8_t uart_choos)
{
	uint8_t Pack_[6];
	
	if(Speed >= 0)
	{
		Speed = Speed;
	}
	else if(Speed < 0)
	{
		Speed = -Speed;
		Speed = Speed + 0x1000;
	}
	
	Pack_[0] = ID;
	Pack_[1] = 0xF6;
	Pack_[2] = (uint8_t)(Speed>>8)&0xff;
	Pack_[3] = (uint8_t)Speed;
	Pack_[4] = ACC;
	Pack_[5] = 0x6B;
	
	if(uart_choos == 1) HAL_UART_Transmit(&huart1,Pack_,6,1);
	Tx_Pack_RS485.Motor_State  = 0xF6;
	Tx_Pack_RS485.Motor_ID = uart_choos;
	
	return HAL_OK;
}

int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC,uint8_t uart_choos)
{
	uint8_t Pack_[9];
	
	Pos = Pos*8.89;
	if(Pos >= 0)
	{
		Pos = Pos;
	}
	else if(Pos < 0)
	{
		Pos = -Pos;
		Speed = Speed + 0x1000;
	}
	
	Pack_[0] = ID;
	Pack_[1] = 0xFD;
	Pack_[2] = (uint8_t)(Speed>>8)&0xff;
	Pack_[3] = (uint8_t)Speed;
	Pack_[4] = ACC;
	Pack_[5] = (uint8_t)(Pos>>16)&0xff;
	Pack_[6] = (uint8_t)(Pos>>8)&0xff;
	Pack_[7] = (uint8_t)Pos;
	Pack_[8] = 0x6B;

	if(uart_choos == 1) HAL_UART_Transmit(&huart1,Pack_,9,1);
	return HAL_OK;
}

int Get_Real_Position(uint8_t ID)
{
	uint8_t Pack_[3];
	
	Pack_[0] = ID;
	Pack_[1] = 0x36;
	Pack_[2] = 0x6B;

	HAL_UART_Transmit(&huart1,Pack_,3,1);
	Get_Pos_Instruction_Excution();
	
	return HAL_OK;	
}

void ControlSpeed(uint8_t ID,float speed){//speed单位为r/s

	switch(ID)
		{
		case 4:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,1);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,0);//dir电平控制方向
			}
			float f1 = speed*MStep*(360/1.8);
			float AutoLoad1 = CLK/f1/(Pre+1)-1;
			AutoLoad1 = Minos_Pilos_SiShiWuRu(&AutoLoad1);

			__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad1/2);
			__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad1);
			break;
		case 3:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,0);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,1);//dir电平控制方向
			}
			float f2 = speed*MStep*(360/1.8);
			float AutoLoad2 = CLK/f2/(Pre+1)-1;
			AutoLoad2 = Minos_Pilos_SiShiWuRu(&AutoLoad2);

			__HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,(int)AutoLoad2/2);
			__HAL_TIM_SET_AUTORELOAD(&htim8,AutoLoad2);		
			break;
/*
		case 3:
			if(speed >0){
				speed = speed;
	//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);
			}else{
				speed = -speed;
	//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);//dir电平控制方向
			}
			float f3 = speed*MStep*(360/1.8);
			float AutoLoad3 = CLK/f3/(Pre+1)-1;
			AutoLoad3 = Minos_Pilos_SiShiWuRu(&AutoLoad3);
			
	//		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad3/2);
	//		__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad3);
*/
		}
}

void Get_YunTai_Position(void)
{
	Get_Real_Position(3);
	Get_Real_Position(4);

	YunTai_1.Yaw = Tx_Pack_RS485.Motor_Pos[2];
	YunTai_1.Pitc = Tx_Pack_RS485.Motor_Pos[3];
}

void YunTai_Tracking_PID(Target* Pos_Pose,YunTai* Pos)
{
	float yaw_error,pitch_error;
	
	yaw_error = Pos_Pose->X - Pos->Yaw;
	pitch_error = Pos_Pose->Y - Pos->Pitc;
	
	yaw_error = fabs(yaw_error)<0.3?0:yaw_error;
	pitch_error = fabs(pitch_error)<0.3?0:pitch_error;
	
	pid_traj.M1 = yaw_error*pid_traj.Kp_pos;
	pid_traj.M2 = -pitch_error*pid_traj.Kp_pos;
}
