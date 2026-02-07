#include "RMD_Motor_Control.h"
#include "can.h"
#include "can_filter.h"

CAN_TxHeaderTypeDef TxHeader;
static uint32_t Std_id = 0x280;  
uint32_t TxMailbox = 0; 

void Torque_Control(int16_t ID1_Torque_Val,int16_t ID2_Torque_Val)
{
  uint8_t TxData[8] = {0};
  
  TxHeader.StdId= Std_id;
	TxHeader.IDE = CAN_ID_STD;      
	TxHeader.RTR = CAN_RTR_DATA;	
  TxHeader.DLC = 8;
  TxHeader.TransmitGlobalTime = DISABLE;
    
  TxData[0] = *(uint8_t *)(&ID1_Torque_Val);//电机1扭矩控制低字节
  TxData[1] = *((uint8_t *)(&ID1_Torque_Val)+1);//电机1扭矩控制高字节
  TxData[2] = *(uint8_t *)(&ID2_Torque_Val);//电机2扭矩控制低字节
  TxData[3] = *((uint8_t *)(&ID2_Torque_Val)+1);//电机2扭矩控制低字节
  TxData[4] = 0; 
  TxData[5] = 0;
  TxData[6] = 0;
  TxData[7] = 0;
        
 if (HAL_CAN_AddTxMessage(&hcan1, &TxHeader, TxData, &TxMailbox) != HAL_OK)
 {
   /* Transmission request Error */
   Error_Handler();
 }

}
