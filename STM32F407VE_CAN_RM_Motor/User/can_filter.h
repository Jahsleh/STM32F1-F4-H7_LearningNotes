#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include"can.h"
#include"stdio.h"
#include"IMU_Data.h"


typedef struct
{
	CAN_RxHeaderTypeDef Header;
	uint8_t Data[8];
}CAN_RX_Pakage;



void CAN_Init(void);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hfdcan);
void CAN_Send_Message(CAN_HandleTypeDef* hfdcan,uint32_t ID,uint8_t* pData,uint16_t Len);

#endif
