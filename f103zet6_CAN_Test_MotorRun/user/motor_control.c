#include"motor_control.h"
#include"can_filter.h"


typedef struct
{
	uint8_t REST_Data[8];
	uint8_t FOC_Data[8];
}TxMessage;         

TxMessage Motor_Tx;

void CAN_SetTxPacket(void)
{
	g_CanTxPacket.hdr.StdId = 0x02;			// 标准ID（也可以说是电机ID）
	g_CanTxPacket.hdr.IDE = CAN_ID_STD;			// 标准ID类型
	g_CanTxPacket.hdr.RTR = CAN_RTR_DATA;		// 数据帧
	g_CanTxPacket.hdr.DLC = 0x08;					// 数据长度
}

int Motor_Reset(void)            //马达进入待机模式
{
	Motor_Tx.REST_Data[0] = 0xFF;
	Motor_Tx.REST_Data[1] = 0xFF;
	Motor_Tx.REST_Data[2] = 0xFF;
	Motor_Tx.REST_Data[3] = 0xFF;
	Motor_Tx.REST_Data[4] = 0xFF;
	Motor_Tx.REST_Data[5] = 0xFF;
	Motor_Tx.REST_Data[6] = 0xFF;
	Motor_Tx.REST_Data[7] = 0xFD;
	CAN_SetTxPacket();
	if(HAL_CAN_AddTxMessage(&hcan,&g_CanTxPacket.hdr,Motor_Tx.REST_Data,&g_CanTxPacket.mailbox) != HAL_OK) return -1;
	else return 1;
}

int Motor_Foc_init(void)           //马达进入FOC伺服模式
{
	Motor_Tx.FOC_Data[0] = 0xFF;
	Motor_Tx.FOC_Data[1] = 0xFF;
	Motor_Tx.FOC_Data[2] = 0xFF;
	Motor_Tx.FOC_Data[3] = 0xFF;
	Motor_Tx.FOC_Data[4] = 0xFF;
	Motor_Tx.FOC_Data[5] = 0xFF;
	Motor_Tx.FOC_Data[6] = 0xFF;
	Motor_Tx.FOC_Data[7] = 0xFC;
	CAN_SetTxPacket();
	if(HAL_CAN_AddTxMessage(&hcan, &g_CanTxPacket.hdr, Motor_Tx.FOC_Data,&g_CanTxPacket.mailbox) != HAL_OK) return -1;
  else return 1;
}
/// 0: [position[15-8]]
/// 1: [position[7-0]] 
/// 2: [velocity[11-4]]
/// 3: [velocity[3-0], kp[11-8]]
/// 4: [kp[7-0]]
/// 5: [kd[11-4]]
/// 6: [kd[3-0], torque[11-8]]
/// 7: [torque[7-0]]
int float_to_uint(float x, float x_min, float x_max, int bits){
    /// Converts a float to an unsigned int, given range and number of bits ///
    float span = x_max - x_min;    //最大值和最小值的差值
    float offset = x_min;          //最小值赋给偏移量
    return (int) ((x-offset)*((float)((1<<bits)-1))/span);    //（实际值-offset*（1*2的bits次幂-1）/span
    }
    
    
float uint_to_float(int x_int, float x_min, float x_max, int bits){
    /// converts unsigned int to float, given range and number of bits ///
    float span = x_max - x_min;    
    float offset = x_min;          
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
    }

int RUN_CIR_LOOP(int position,int velocity,int kp,int kd,int torque)           //自由控制
{
		g_CanTxPacket.payload[0]=position>>8;
		g_CanTxPacket.payload[1]=position&0xff; 
	  g_CanTxPacket.payload[2]=velocity>>4;
	  g_CanTxPacket.payload[3]=((velocity&0x000f)<<4)+(kp>>8);
		g_CanTxPacket.payload[4]=kp&0xff;
	  g_CanTxPacket.payload[5]=kd>>4;
	  g_CanTxPacket.payload[6]=((kd&0x000f)<<4)+(torque>>8);
		g_CanTxPacket.payload[7]=torque&0x00ff;	
		CAN_SetTxPacket();
	  if(HAL_CAN_AddTxMessage(&hcan, &g_CanTxPacket.hdr, g_CanTxPacket.payload, &g_CanTxPacket.mailbox) != HAL_OK) return -1;
		else return 1;
}
