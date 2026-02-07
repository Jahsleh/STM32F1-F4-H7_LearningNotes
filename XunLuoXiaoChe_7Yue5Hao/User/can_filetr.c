#include "can_filter.h"
#include "Step_Motor_Control.h"
#include "string.h"

extern Step_Motor Tx_Pack_Can;

void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef sFilterConfig;
	
    sFilterConfig.FilterBank           = 0;												 // 设置过滤器组编号
    sFilterConfig.FilterMode           = CAN_FILTERMODE_IDMASK;		 // 屏蔽位模式
    sFilterConfig.FilterScale          = CAN_FILTERSCALE_32BIT;		 // 32位宽
    sFilterConfig.FilterIdHigh         = 0x0000;			             //也可以说是没有过滤
    sFilterConfig.FilterIdLow          = 0x0000;
    sFilterConfig.FilterMaskIdHigh     = 0x0000;
    sFilterConfig.FilterMaskIdLow      = 0x0000;
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;						 // 过滤器组关联到FIFO0
    sFilterConfig.FilterActivation     = ENABLE;									 // 激活过滤器
    sFilterConfig.SlaveStartFilterBank = 14;											 // 设置从CAN的起始过滤器编号，本单片机只有一个CAN，顾此参数无效
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

CAN_TxPacketTypeDef g_CanTxPacket;

uint8_t CAN_Transmit(CAN_TxPacketTypeDef* packet)     
{
	if(HAL_CAN_AddTxMessage(&hcan1, &packet->hdr, packet->payload, &packet->mailbox) != HAL_OK)      //发送失败返回1
		return 1;
	return 0;
}

void CAN_Init(void)
{
    CAN_Filter_Config();     //过滤器函数
    HAL_CAN_Start(&hcan1);    //开启can总线
    HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);					// 使能CAN接收中断
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *canHandle)      //can中断回调函数
{
	static CAN_RxPacketTypeDef packet;
	
    // CAN数据接收
    if (canHandle->Instance == hcan1.Instance)
    {
        if (HAL_CAN_GetRxMessage(canHandle, CAN_RX_FIFO0, &packet.hdr, packet.payload) == HAL_OK)		// 获得接收到的数据头和数据
        {
					if(packet.hdr.DLC == 6 && packet.payload[5] == 0x6B)
					{
						switch (packet.hdr.StdId)
						{
							case 1:
								Tx_Pack_Can.Motor_Pos[0] = (((int32_t)(((int32_t)packet.payload[1]<<24)|((int32_t)packet.payload[2]<<16)|((int32_t)packet.payload[3]<<8)|((int32_t)packet.payload[4]<<0))))/65535.0f;
								Tx_Pack_Can.Motor_ID = 1;
								Tx_Pack_Can.Motor_State = 0x36;
								break;
							case 2:
								Tx_Pack_Can.Motor_Pos[1] = (((int32_t)(((int32_t)packet.payload[1]<<24)|((int32_t)packet.payload[2]<<16)|((int32_t)packet.payload[3]<<8)|((int32_t)packet.payload[4]<<0))))/65535.0f;
								Tx_Pack_Can.Motor_ID = 2;
								Tx_Pack_Can.Motor_State = 0x36;
								break;							
							default: break;
						}
						
					}
					if(packet.hdr.DLC == 3 && packet.payload[2] == 0x6B)
					{
						switch (packet.hdr.StdId)
						{
							case 1:
								Tx_Pack_Can.Motor_ID = 1;
								Tx_Pack_Can.Motor_State = packet.payload[1];
								break;
							case 2:
								Tx_Pack_Can.Motor_ID = 2;
								Tx_Pack_Can.Motor_State = packet.payload[1];
								break;
							default: break;
						}
					}
//					printf("\r\n\r\n\r\n################### CAN RECV ###################\r\n");
//					printf("STID:0x%X\r\n",packet.hdr.StdId);         //打印标准ID
//					printf("DLC :%d\r\n", packet.hdr.DLC);            //打印数据长度
//					printf("DATA:");
//					for(int i = 0; i < packet.hdr.DLC; i++)           //打印收到的数据
//					{
//						printf("0x%02X ", packet.payload[i]);
//					}
					memset(&packet,0x00,sizeof(packet));
          HAL_CAN_ActivateNotification(canHandle, CAN_IT_RX_FIFO0_MSG_PENDING);						// 再次使能FIFO0接收中断
        }
    }
}
