#ifndef CAN_FILTER_H
#define CAN_FILTER_H

#include"can.h"
#include"stdio.h"

typedef struct
{
	uint32_t mailbox;
	CAN_TxHeaderTypeDef hdr;
	uint8_t payload[8];
}CAN_TxPacketTypeDef;

typedef struct
{
	CAN_RxHeaderTypeDef hdr;
	uint8_t payload[8];
}CAN_RxPacketTypeDef;

extern CAN_TxPacketTypeDef g_CanTxPacket;


uint8_t CAN_Transmit(CAN_TxPacketTypeDef* packet);
void CAN_Init(void);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *canHandle);
void CAN_SetTxPacket(void);

#endif
