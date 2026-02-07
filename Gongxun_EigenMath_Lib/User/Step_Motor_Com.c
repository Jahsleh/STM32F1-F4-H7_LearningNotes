#include "Step_Motor_Com.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"

uint8_t cmd_id;
extern uint8_t aRxBuffer;			//接收中断缓冲
extern uint8_t Uart1_Rx_Cnt;		//接收缓冲计数
extern uint8_t Rx_Pack[6];

Step_Motor_Speed Tx_Pack_Speed;
Step_Motor_Pos Tx_Pack_Pos;
Step_Motor_Pos_RX Rx_Pack_Pos;
Step_Motor_Rx Uart1_Rx;

int Instruction_Excution_Test(uint8_t motor_id,uint8_t cmd_id)
{
	while(1)
	{
		HAL_Delay(1);
		if(Uart1_Rx.Speed_State[1] == 0x01 && ((Uart1_Rx.Speed_State[0]+Uart1_Rx.Speed_State[1])&0xff) == Uart1_Rx.Speed_State[2])
		{
			memset(Uart1_Rx.Speed_State,0x00,sizeof(Uart1_Rx.Speed_State)); //清空数组
			Uart1_Rx_Cnt = 0;
			return HAL_OK;
		}		
	}
}
int Get_Pos_Instruction_Excution(uint8_t motor_id,uint8_t cmd_id)
{
	while(1)
	{
//		printf("编码器接受：%d,%d,%d,%d,%d,%d\n",Uart1_Rx.Encoder[0],Uart1_Rx.Encoder[1],Uart1_Rx.Encoder[2],Uart1_Rx.Encoder[3],Uart1_Rx.Encoder[4],Uart1_Rx.Encoder[5]);
		HAL_Delay(1);		
		if(((Uart1_Rx.Encoder[0]+Uart1_Rx.Encoder[1]+Uart1_Rx.Encoder[2]+Uart1_Rx.Encoder[3]+Uart1_Rx.Encoder[4])&0xff) == Uart1_Rx.Encoder[5])
		{
			if(Uart1_Rx.Encoder[0] == 0xe0)
			{
				Rx_Pack_Pos.Motor_Pos[0] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}		
			else if(Uart1_Rx.Encoder[0] == 0xe1)
			{
				Rx_Pack_Pos.Motor_Pos[1] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}		
			else if(Uart1_Rx.Encoder[0] == 0xe2)
			{
				Rx_Pack_Pos.Motor_Pos[2] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}		
			else if(Uart1_Rx.Encoder[0] == 0xe3)
			{
				Rx_Pack_Pos.Motor_Pos[3] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}
			else if(Uart1_Rx.Encoder[0] == 0xe4)
			{
				Rx_Pack_Pos.Motor_Pos[4] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}		
			else if(Uart1_Rx.Encoder[0] == 0xe5)
			{
				Rx_Pack_Pos.Motor_Pos[5] = ((Uart1_Rx.Encoder[1]<<24) + (Uart1_Rx.Encoder[2]<<16) + (Uart1_Rx.Encoder[3]<<8) + (Uart1_Rx.Encoder[4]));
			}			
			memset(Uart1_Rx.Encoder,0x00,sizeof(Uart1_Rx.Encoder)); //清空数组
//			Uart1_Rx_Cnt = 0;
			return HAL_OK;
		}
	}
}

int Instruction_Excution_Pos(uint8_t motor_id,uint8_t cmd_id)
{
	while(1)
	{
		HAL_Delay(1);	
		if(((Uart1_Rx.Pos_State[0]+Uart1_Rx.Pos_State[1])&0xff) == Uart1_Rx.Pos_State[2] && Uart1_Rx.Pos_State[1] == 0x02)
		{
			printf("位置接受：%d,%d,%d\n",Uart1_Rx.Pos_State[0],Uart1_Rx.Pos_State[1],Uart1_Rx.Pos_State[2]);
			memset(Uart1_Rx.Pos_State,0x00,sizeof(Uart1_Rx.Pos_State)); //清空数组
			return HAL_OK;
		}
	}
}

int Step_Motor_Speed_Control(uint8_t motor_id,int motor_speed)
{
	uint8_t Direction;
	uint8_t pack[4];
	Tx_Pack_Speed.Motor_ID = motor_id;
	Tx_Pack_Speed.CMD_ID = 0xf6;
	if(motor_speed >= 0)
	{
		Direction = 0;
	}
	else
	{
		Direction = 0x80;
		motor_speed = -motor_speed;
	}
	Tx_Pack_Speed.Motor_Speed = motor_speed | Direction;
	Tx_Pack_Speed.Check_Num = (Tx_Pack_Speed.Motor_ID + Tx_Pack_Speed.CMD_ID + Tx_Pack_Speed.Motor_Speed) & 0xff;
	
	memcpy(pack,&Tx_Pack_Speed,4);

//	HAL_UART_Transmit(&huart1,pack,4,0xff);
	HAL_UART_Transmit_DMA(&huart1,pack,4);
	
	HAL_Delay(1);
	
	return 0;//Instruction_Excution_Test(Tx_Pack_Speed.Motor_ID,Tx_Pack_Speed.CMD_ID);
}

int Step_Motor_Pos_Control(uint8_t motor_id,int motor_speed,float motor_pos)
{
	memset(Rx_Pack,0x00,sizeof(Rx_Pack)); //清空数组
	Uart1_Rx_Cnt = 0;		
	uint8_t Direction;
	float Pulse;
	uint8_t pack[8];
	Tx_Pack_Pos.Motor_ID = motor_id;
	Tx_Pack_Pos.CMD_ID = 0xfd;
	if(motor_pos >= 0)
	{
		Direction = 0;
	}
	else
	{
		Direction = 0x80;
		motor_pos = -motor_pos;
	}
	Tx_Pack_Pos.Motor_Speed = motor_speed | Direction;
	
	pack[0] = Tx_Pack_Pos.Motor_ID;
	pack[1] = Tx_Pack_Pos.CMD_ID;
	pack[2] = Tx_Pack_Pos.Motor_Speed;
	
	Pulse = motor_pos*142.2f;
	Tx_Pack_Pos.Motor_Pos = Pulse;
	pack[3] = (Tx_Pack_Pos.Motor_Pos>>24)&0xff;
	pack[4] = (Tx_Pack_Pos.Motor_Pos>>16)&0xff;
	pack[5] = (Tx_Pack_Pos.Motor_Pos>>8)&0xff;
	pack[6] = Tx_Pack_Pos.Motor_Pos&0xff;	
	
	Tx_Pack_Pos.Check_Num = (Tx_Pack_Pos.Motor_ID + Tx_Pack_Pos.CMD_ID + \
	Tx_Pack_Pos.Motor_Speed + pack[6] + pack[5] + pack[4] + pack[3]) & 0xff;
	
	pack[7] = Tx_Pack_Pos.Check_Num;

//	HAL_UART_Transmit(&huart1,pack,8,0xff);	
	HAL_UART_Transmit_DMA(&huart1,pack,8);
	
	return Instruction_Excution_Pos(Tx_Pack_Pos.Motor_ID,Tx_Pack_Pos.CMD_ID);
}

int Step_Motor_Resive_Real_Pos(uint8_t motor_id)
{
	uint8_t Tx_pack[3];
	Rx_Pack_Pos.Motor_ID = motor_id;
	Rx_Pack_Pos.CMD_ID = 0x36;

	Rx_Pack_Pos.Check_Num = (Rx_Pack_Pos.Motor_ID + Rx_Pack_Pos.CMD_ID) & 0xff;
	
	Tx_pack[0] = Rx_Pack_Pos.Motor_ID;
	Tx_pack[1] = Rx_Pack_Pos.CMD_ID;
	Tx_pack[2] = Rx_Pack_Pos.Check_Num;
	
//	HAL_UART_Transmit(&huart1,Tx_pack,3,0xff);
	HAL_UART_Transmit_DMA(&huart1,Tx_pack,3);
	
	return Get_Pos_Instruction_Excution(Rx_Pack_Pos.Motor_ID,Rx_Pack_Pos.CMD_ID);	
}
