#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"

#define CLK 72000000
#define Pre 72-1
#define MStep 16
extern TIM_HandleTypeDef htim1;
TIM_Base_InitTypeDef Structure1,Structure2;

Step_Motor Tx_Pack_RS485;
Fk_ Chassis_Speed;
Fk_ Chassis_Odem;
Trans_Param Odem;
Ang ang1;
PID_ pid_traj;
extern uint8_t Uart1_Rx_Buff[6];
extern struct User_USART JY901_data;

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

int Instruction_Excution_Test(uint8_t motor_id)
{
	while(1)
	{
		HAL_Delay(1);
		if(Tx_Pack_RS485.Motor_State == 0x01 && motor_id == Tx_Pack_RS485.Motor_ID)
		{
			Tx_Pack_RS485.Motor_ID = 0;
			Tx_Pack_RS485.Motor_State = 0;			
			return HAL_OK;
		}
	}
}
int Get_Pos_Instruction_Excution(void)
{
	if(Uart1_Rx_Buff[5] == 0x6B)
	{
		if(Uart1_Rx_Buff[0] == 0x01)
		{
			Tx_Pack_RS485.Motor_Pos[0] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}		
		else if(Uart1_Rx_Buff[0] == 0x02)
		{
			Tx_Pack_RS485.Motor_Pos[1] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}		
		else if(Uart1_Rx_Buff[0] == 0x03)
		{
			Tx_Pack_RS485.Motor_Pos[2] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}		
		else if(Uart1_Rx_Buff[0] == 0x04)
		{
			Tx_Pack_RS485.Motor_Pos[3] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}
		else if(Uart1_Rx_Buff[0] == 0x05)
		{
			Tx_Pack_RS485.Motor_Pos[4] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}		
		else if(Uart1_Rx_Buff[0] == 0x06)
		{
			Tx_Pack_RS485.Motor_Pos[5] = (((int32_t)(((int32_t)Uart1_Rx_Buff[1]<<24)|((int32_t)Uart1_Rx_Buff[2]<<16)|((int32_t)Uart1_Rx_Buff[3]<<8)|((int32_t)Uart1_Rx_Buff[4]<<0))))/65535.0f;
		}			
		Tx_Pack_RS485.Motor_ID = Uart1_Rx_Buff[0];
		Tx_Pack_RS485.Motor_State = 0x01;
		memset(Uart1_Rx_Buff,0x00,sizeof(Uart1_Rx_Buff)); //清空数组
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
	Instruction_Excution_Test(ID);
	
	return HAL_OK;	
}

void ControlSpeed(uint8_t ID,float speed){//speed单位为r/s

	switch(ID){
	case 1:
		if(speed >0){
			speed = speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);
		}else{
			speed = -speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);//dir电平控制方向
		}
		int f1 = (int)speed*MStep*(360/1.8);
		int AutoLoad1 = (int)CLK/f1/(Pre+1)-1;

		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad1/2);
		__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad1);
		break;
	case 2:
		if(speed >0){
			speed = speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);
		}else{
			speed = -speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);//dir电平控制方向
		}
		int f2 = (int)speed*MStep*(360/1.8);
		int AutoLoad2 = (int)CLK/f2/(Pre+1)-1;

		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad2/2);
		__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad2);
	case 3:
		if(speed >0){
			speed = speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);
		}else{
			speed = -speed;
//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);//dir电平控制方向
		}
		int f3 = (int)speed*MStep*(360/1.8);
		int AutoLoad3 = (int)CLK/f3/(Pre+1)-1;

		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad3/2);
		__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad3);
	}

}