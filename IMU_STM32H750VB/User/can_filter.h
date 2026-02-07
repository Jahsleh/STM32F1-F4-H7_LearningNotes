#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include"fdcan.h"
#include"stdio.h"
#include"IMU_Data.h"


typedef struct
{
	FDCAN_RxHeaderTypeDef Header;
	uint8_t Data[8];
}FDCAN_RX_Pakage;



void CAN_Init(void);
void FDCAN_Send_Message(FDCAN_HandleTypeDef* hfdcan,uint32_t ID,uint8_t* pData,uint16_t Len);

#endif
