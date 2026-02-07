#include"can_filter.h"
#include"Hub_MOtor_Com.h"
#include"usart.h"

extern uint8_t FDCAN_RX_nine[10][8];
extern uint8_t FDCAN_RX_IMU[64];
extern uint8_t FDCAN_RX_AHRS[56];
extern int imutype;
extern int ahrstype;
const uint32_t CAN_BASE_ID = 0x1555AAA0;
CanMessage_t rxmsg;
FDCAN_TxHeaderTypeDef FDCAN_TX_Header;
FDCAN_RX_Pakage Recive_Pakage;
extern Hub_Motor_Pakage Message_TX;

void CAN_Filter_Config(void)
{
	FDCAN_FilterTypeDef FilterConfig;

	FilterConfig.IdType               = FDCAN_STANDARD_ID;
	FilterConfig.FilterIndex          = 0;
	FilterConfig.FilterType           = FDCAN_FILTER_MASK;
	FilterConfig.FilterConfig         = FDCAN_FILTER_TO_RXFIFO0;
	FilterConfig.FilterID1            = 0x0000;
	FilterConfig.FilterID2            = 0x0000;
	if (HAL_FDCAN_ConfigFilter(&hfdcan1, &FilterConfig) != HAL_OK)
	{
			Error_Handler();
	}
}

void CAN_Init(void)
{
	CAN_Filter_Config();     //过滤器函数
	HAL_FDCAN_Start(&hfdcan1);    //开启can总线
	HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);					// 使能CAN接收中断
}
int Flag = 0;
void FDCAN_Send_Message(FDCAN_HandleTypeDef* hfdcan,uint32_t ID,uint8_t* pData,uint16_t Len)
{
	FDCAN_TX_Header.Identifier=ID;                             //32位ID
	FDCAN_TX_Header.IdType=FDCAN_STANDARD_ID;                  //标准ID
	FDCAN_TX_Header.TxFrameType=FDCAN_DATA_FRAME;              //数据帧
	FDCAN_TX_Header.DataLength=Len;                            //数据长度
	FDCAN_TX_Header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;      //设置错误状态表示    
	FDCAN_TX_Header.BitRateSwitch=FDCAN_BRS_OFF;               //关闭速率切换
	FDCAN_TX_Header.FDFormat=FDCAN_CLASSIC_CAN;                //传统的CAN模式
	FDCAN_TX_Header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;     //无发送事件
	FDCAN_TX_Header.MessageMarker=0;                           

	if((HAL_FDCAN_AddMessageToTxFifoQ(hfdcan,&FDCAN_TX_Header,pData)) == HAL_OK) Flag = 1;   //printf("发送成功");   //发送	
//	else printf("发送失败");
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan,uint32_t RxFifo0ITs)      //can中断回调函数
{
	static FDCAN_RX_Pakage packet;
	
	uint8_t i,k;
	static uint8_t imu_flag = 0;
	static uint8_t acc_flag = 0;
	
  static uint8_t Count_can = 0;
	static uint8_t last_num = 0;
	//FDCAN数据接收
	if (hfdcan == &hfdcan1)
	{
		if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &packet.Header, packet.Data) == HAL_OK)		// 获得接收到的数据头和数据
		{
			if(Recive_Pakage.Header.Identifier != ODrive_Heartbeat_Message)
			{
			rxmsg.id = Recive_Pakage.Header.Identifier;
			rxmsg.len = Recive_Pakage.Header.DataLength;
			rxmsg.rtr = Recive_Pakage.Header.RxFrameType;
				for(int i = 0;i < 8;i++)
				{
					Message_TX.data_can[i] = packet.Data[i];
				}
			}
			if(packet.Data[0]==0xFC && last_num==0xFD) //判断有帧头帧尾，上一帧数据的帧尾在这一帧帧头之前
			{
				Count_can=1;	
				if((packet.Data[1]==TYPE_IMU)&&(packet.Data[2]==IMU_LEN))   
					imu_flag=1;
				if((packet.Data[1]==TYPE_AHRS)&&(packet.Data[2]==AHRS_LEN))
					acc_flag=1;
			}
			last_num=packet.Data[7];
			if(Count_can)  //确认数据有效，开始接收数据
			{
				 for(i=0;i<8;i++)
				{ 
					FDCAN_RX_nine[Count_can-1][i]=packet.Data[i];	 //将原始数据存放至二维数组中
				}
				Count_can=Count_can+1;
			}	
			if(imu_flag==1 && Count_can==IMU_CAN)
			{
				Count_can=0;
				imu_flag=0;
				imutype=1;
				for(k=0;k<(IMU_CAN-1);k++)
				{
					for(i=0;i<8;i++)
					{
						FDCAN_RX_IMU[i+(k*8)]=FDCAN_RX_nine[k][i];  //将本帧数据保存至FDCAN_RX_IMU数组中
					}
				}
			}
			if(acc_flag==1 && Count_can==AHRS_CAN)
			{
				Count_can=0;
				acc_flag=0;
				ahrstype=1;
				for(k=0;k<(AHRS_CAN-1);k++)
				{
					for(i=0;i<8;i++)
					{
						FDCAN_RX_AHRS[i+(k*8)]=FDCAN_RX_nine[k][i];  //将本帧数据保存至rximu数组中
					}
				}
			}			
			HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE,0);						// 再次使能FIFO0接收中断
		}
	}
}
