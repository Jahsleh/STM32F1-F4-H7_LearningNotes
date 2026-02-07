#include"can_filter.h"
#include"motor_control.h"

int CAN_Filter_Config(void)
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
    sFilterConfig.SlaveStartFilterBank = 0;											 // 设置从CAN的起始过滤器编号，本单片机只有一个CAN，顾此参数无效
    HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig);
	  sFilterConfig.SlaveStartFilterBank = 14;
    sFilterConfig.FilterBank = 14;
}

CAN_TxPacketTypeDef g_CanTxPacket;

uint8_t CAN_Transmit(CAN_TxPacketTypeDef* packet)     
{
	if(HAL_CAN_AddTxMessage(&hcan1, &packet->hdr, packet->payload, &packet->mailbox) != HAL_OK)    //发送失败返回1
		return 1;
	return 0;
}
int flag1 = 0;
void CAN_Init(void)
{
    flag1 = CAN_Filter_Config();     //过滤器函数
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
					printf("\r\n\r\n\r\n################### CAN RECV ###################\r\n");
					printf("STID:0x%X\r\n",packet.hdr.StdId);         //打印标准ID
					printf("DLC :%d\r\n", packet.hdr.DLC);            //打印数据长度
					printf("DATA:");
					for(int i = 0; i < packet.hdr.DLC; i++)           //打印收到的数据
					{
						printf("0x%02X ", packet.payload[i]);
					}
          HAL_CAN_ActivateNotification(canHandle, CAN_IT_RX_FIFO0_MSG_PENDING);						// 再次使能FIFO0接收中断
        }
				CanMessage_t rxmsg;
				rxmsg.id = packet.hdr.StdId;
				rxmsg.len = packet.hdr.DLC;
				rxmsg.rtr = packet.hdr.RTR;
    }
}
