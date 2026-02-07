#include "Step_Motor_Control.h"
#include "can_filter.h"

Step_Motor Tx_Pack_Can;
CAN_TxHeaderTypeDef TxHeader;

int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC)
{
	uint8_t Pack_[5];
	
	if(Speed >= 0)
	{
		Speed = Speed;
	}
	else if(Speed < 0)
	{
		Speed = -Speed;
		Speed = Speed + 0x1000;
	}
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 5;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0xF6;
	Pack_[1] = (uint8_t)(Speed>>8)&0xff;
	Pack_[2] = (uint8_t)Speed;
	Pack_[3] = ACC;
	Pack_[4] = 0x6B;
	
	HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box);
	while(Tx_Pack_Can.Motor_State != 0x02 && Tx_Pack_Can.Motor_ID != ID)
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;
	
	return HAL_OK;	
//	if(HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC)
{
	uint8_t Pack_[8];
	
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
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 8;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0xFD;
	Pack_[1] = (uint8_t)(Speed>>8)&0xff;
	Pack_[2] = (uint8_t)Speed;
	Pack_[3] = ACC;
	Pack_[4] = (uint8_t)(Pos>>16)&0xff;
	Pack_[5] = (uint8_t)(Pos>>8)&0xff;
	Pack_[6] = (uint8_t)Pos;
	Pack_[7] = 0x6B;

	HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box);
	while(Tx_Pack_Can.Motor_State != 0x9F && Tx_Pack_Can.Motor_ID != ID)
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;
	
	return HAL_OK;
//	if(HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

int Get_Real_Position(uint8_t ID)
{
	uint8_t Pack_[2];
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 2;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0x36;
	Pack_[1] = 0x6B;
	
	HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box);
	while(Tx_Pack_Can.Motor_State != 0x36 && Tx_Pack_Can.Motor_ID != ID)
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;	
	
	return HAL_OK;
//	if(HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

int CAN_Test(void)
{
	uint8_t Pack_[8];
	
	TxHeader.StdId = 0x10;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 8;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0x36;
	Pack_[1] = 0x6B;
	Pack_[2] = 0x36;
	Pack_[3] = 0x6B;
	Pack_[4] = 0x36;
	Pack_[5] = 0x6B;
	Pack_[6] = 0x36;
	Pack_[7] = 0x6B;	
	
	if(HAL_CAN_AddTxMessage(&hcan1,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
		return HAL_ERROR;
	return HAL_OK;	
}
