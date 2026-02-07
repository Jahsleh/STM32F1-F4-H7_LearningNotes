#include"can_filter.h"
#include"Hub_MOtor_Com.h"
#include"usart.h"

extern uint8_t CAN_RX_nine[10][8];
extern uint8_t CAN_RX_IMU[64];
extern uint8_t CAN_RX_AHRS[56];
extern int imutype;
extern int ahrstype;

CanMessage_t rxmsg;
CAN_TxHeaderTypeDef CAN_TX_Header;
CAN_RX_Pakage Recive_Pakage;
extern Hub_Motor_Pakage Message_TX;

void CAN_Filter_Config(void)
{
	CAN_FilterTypeDef FilterConfig;

  FilterConfig.FilterActivation = ENABLE;
	FilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	FilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	FilterConfig.FilterIdHigh = 0x0000;
	FilterConfig.FilterIdLow = 0x0000;
	FilterConfig.FilterMaskIdHigh = 0x0000;
	FilterConfig.FilterMaskIdLow = 0x0000;
	FilterConfig.FilterBank = 0;
	FilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
	if (HAL_CAN_ConfigFilter(&hcan1, &FilterConfig) != HAL_OK)
	{
			Error_Handler();
	}
}

void CAN_Init(void)
{
	CAN_Filter_Config();     //过滤器函数
	HAL_CAN_Start(&hcan1);    //开启can总线
	HAL_CAN_ActivateNotification(&hcan1,CAN_IT_RX_FIFO0_MSG_PENDING);					// 使能CAN接收中断
}
int Flag = 0;
void CAN_Send_Message(CAN_HandleTypeDef* hfdcan,uint32_t ID,uint8_t* pData,uint16_t Len)
{
	CAN_TX_Header.StdId=ID;                             //32位ID
	CAN_TX_Header.IDE=CAN_ID_STD;                  //标准ID
	CAN_TX_Header.RTR=CAN_RTR_DATA;              //数据帧
	CAN_TX_Header.DLC=Len;                            //数据长度                    
	uint32_t Send_mail_box = 0;
	if((HAL_CAN_AddTxMessage(hfdcan,&CAN_TX_Header,pData,&Send_mail_box)) == HAL_OK) Flag = 1;   //发送	
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)      //can中断回调函数
{
	static CAN_RX_Pakage packet;
	
	uint8_t i,k;
	static uint8_t imu_flag = 0;
	static uint8_t acc_flag = 0;
	
  static uint8_t Count_can = 0;
	static uint8_t last_num = 0;
	//FDCAN数据接收
	if (hcan == &hcan1)
	{
		if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &packet.Header, packet.Data) == HAL_OK)		// 获得接收到的数据头和数据
		{
			if(Recive_Pakage.Header.StdId == 0x209)
			{
				rxmsg.id = Recive_Pakage.Header.StdId;
				rxmsg.len = Recive_Pakage.Header.DLC;
				rxmsg.rtr = Recive_Pakage.Header.RTR;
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
					CAN_RX_nine[Count_can-1][i]=packet.Data[i];	 //将原始数据存放至二维数组中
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
						CAN_RX_IMU[i+(k*8)]=CAN_RX_nine[k][i];  //将本帧数据保存至FDCAN_RX_IMU数组中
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
						CAN_RX_AHRS[i+(k*8)]=CAN_RX_nine[k][i];  //将本帧数据保存至rximu数组中
					}
				}
			}			
			HAL_CAN_ActivateNotification(hcan, CAN_IT_RX_FIFO0_MSG_PENDING);						// 再次使能FIFO0接收中断
		}
	}
}
