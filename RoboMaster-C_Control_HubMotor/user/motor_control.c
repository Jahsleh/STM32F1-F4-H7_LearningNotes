#include"motor_control.h"
#include"can_filter.h"
#include"string.h"

//extern FDCAN_TxHeaderTypeDef FDCAN_TX_Header;
Hub_Motor_Pakage Message_TX;

OdriveState_t odrive_state;
OdriveAxisSetState_t odrive_set_axis0;
OdriveAxisGetState_t odrive_get_axis0;
OdriveAxisSetState_t odrive_set_axis1;
OdriveAxisGetState_t odrive_get_axis1;

void Hub_Motor_TX_Mes(uint16_t Node_ID,uint16_t CMD_ID,uint8_t Len,int64_t Input)
{
	uint32_t FDCAN_ID;
//	Message_TX.data_input = Input;
	g_CanTxPacket.hdr.StdId = (Node_ID << 5) + CMD_ID;
	g_CanTxPacket.payload[0] = 5;
	g_CanTxPacket.payload[1] = 0;
	g_CanTxPacket.payload[2] = 0;
	g_CanTxPacket.payload[3] = 0;
	g_CanTxPacket.payload[4] = 1;
	g_CanTxPacket.payload[5] = 0;
	g_CanTxPacket.payload[6] = 0;
	g_CanTxPacket.payload[7] = 0;
	for(int i=0;i<7;i++)
	{
		printf("%d\n",g_CanTxPacket.payload[i]);
	}
	g_CanTxPacket.hdr.RTR = CAN_RTR_REMOTE;
	g_CanTxPacket.hdr.DLC = 8;
	CAN_Transmit(&g_CanTxPacket);
}

uint8_t odrive_handle_msg(CanMessage_t *msg)
{
    uint8_t first_word[4];
    uint8_t second_word[4];
    if (msg->len == 8)
    {
        memcpy(&first_word, &msg->buf, 4);
        second_word[3] = msg->buf[7];
        second_word[2] = msg->buf[6];
        second_word[1] = msg->buf[5];
        second_word[0] = msg->buf[4];
    }
    else if (msg->len == 4)
    {
        memcpy(&first_word, &msg->buf, 4);
    }

    OdriveAxisGetState_t *odrive_get;
    if ((msg->id & AXIS0_NODE_ID) == AXIS0_NODE_ID) //  Mask off the first 5 bits of the 11 bit id
    {
        odrive_get = &odrive_get_axis0;
    }
    else if ((msg->id & AXIS1_NODE_ID) == AXIS1_NODE_ID)
    {
        odrive_get = &odrive_get_axis1;
    }
    else
    {
        return 1; // Not an axis
    }

    if (msg->rtr == 0)
    {
        switch (msg->id & 15) // Mask out the first 5 bits,注意0b1111是二进制，编译会报错，转换十进制是15进行替换
        {
        case (ODrive_Heartbeat_Message):
            memcpy(&odrive_get->axis_error, &first_word, sizeof(uint32_t));
            memcpy(&odrive_get->axis_current_state, &second_word, sizeof(uint32_t));
            break;
        case (Get_Encoder_Estimates):
            memcpy(&odrive_get->encoder_pos_estimate, &first_word, sizeof(float));
            memcpy(&odrive_get->encoder_vel_estimate, &second_word, sizeof(float));
            break;
        case (Get_Encoder_Count):
            memcpy(&odrive_get->encoder_shadow_count, &first_word, sizeof(uint32_t));
            memcpy(&odrive_get->encoder_cpr_count, &second_word, sizeof(uint32_t));
            break;
        case (Get_Motor_Error):
            memcpy(&odrive_get->motor_error, &first_word, sizeof(uint32_t));
            break;
        case (Get_Encoder_Error):
            memcpy(&odrive_get->encoder_error, &first_word, sizeof(uint32_t));
            break;
        case (Get_Vbus_Voltage):
            memcpy(&odrive_state.vbus_voltage, &first_word, sizeof(float));
            break;
        default:
            return 1;
            break;
        }
    }
    return 0;
}

//uint8_t odrive_fdcan_write(Axis_t axis, Odrive_CMD_ID msg)
//{
////	FDCAN_TX_Header.Identifier=ID;                             //32位ID
////	FDCAN_TX_Header.IdType=FDCAN_STANDARD_ID;                  //标准ID
////	FDCAN_TX_Header.TxFrameType=FDCAN_DATA_FRAME;              //数据帧
////	FDCAN_TX_Header.DataLength=Len;                            //数据长度
////	FDCAN_TX_Header.ErrorStateIndicator=FDCAN_ESI_ACTIVE;      //设置错误状态表示    
////	FDCAN_TX_Header.BitRateSwitch=FDCAN_BRS_OFF;               //关闭速率切换
////	FDCAN_TX_Header.FDFormat=FDCAN_CLASSIC_CAN;                //传统的CAN模式
////	FDCAN_TX_Header.TxEventFifoControl=FDCAN_NO_TX_EVENTS;     //无发送事件
////	FDCAN_TX_Header.MessageMarker=0;
//	uint32_t can_error = HAL_FDCAN_GetError(&hfdcan1);
//	if (can_error == HAL_FDCAN_ERROR_NONE)
//	{
//			uint8_t data[8];
//			uint8_t tmp_word[4]; // TODO: Get rid of this with better mem management
//			OdriveAxisSetState_t *odrive_set;
//			if (axis == Axis0)
//			{
//					header.StdId = AXIS0_NODE_ID + msg;
//					odrive_set = &odrive_set_axis0;
//			}
//			else if (axis == Axis1)
//			{
//					header.StdId = AXIS1_NODE_ID + msg;
//					odrive_set = &odrive_set_axis1;
//			}
//			else
//			{
//					return -1;
//			}

//			switch (msg)
//			{
//			case ODrive_Estop_Message:
//					/* TODO: Implement */
//					break;
//			case Get_Motor_Error:
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Get_Encoder_Error:
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Get_Sensorless_Error:
//					/* TODO: Implement */
//					break;
//			case Set_Axis_Node_ID:
//					/* TODO: Implement */
//					break;
//			case Set_Axis_Requested_State:
//					memcpy(&data, &odrive_set->requested_state, 4);
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Set_Axis_Startup_Config:
//					/* TODO: Implement */
//					break;
//			case Get_Encoder_Estimates:
//					FDCAN_TX_Header.TxFrameType = FDCAN_REMOTE_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Get_Encoder_Count:
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Set_Controller_Modes:
//					data[0] = odrive_set->control_mode;
//					data[4] = odrive_set->input_mode;
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 8;
//					break;
//			case Set_Input_Pos:
//					memcpy(&data, &odrive_set->input_pos, 4);
//					data[4] = odrive_set->vel_ff & 0x00FF;
//					data[5] = odrive_set->vel_ff >> 8;
//					data[6] = odrive_set->current_ff & 0x00FF;
//					data[7] = odrive_set->current_ff >> 8;
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 8;
//					break;
//			case Set_Input_Vel:
//					memcpy(&data, &odrive_set->input_vel, 4);
//					data[4] = odrive_set->current_ff & 0x00FF;
//					data[5] = odrive_set->current_ff >> 8;
//			printf("%d--------%d\n",odrive_set->input_vel,odrive_set->current_ff);
//			for(int i = 0;i<6;i++)
//			{
//				printf("%d\n",data[i]);
//			}
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 6;
//					break;
//			case Set_Input_Torque:
//					memcpy(&data, &odrive_set->input_current, 4);
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Set_Limits:
//					memcpy(&data, &odrive_set->vel_limit, 4);
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Start_Anticogging:
//					FDCAN_TX_Header.TxFrameType = FDCAN_REMOTE_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Set_Traj_Vel_Limit:
//					memcpy(&data, &odrive_set->traj_vel_limit, 4);
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Set_Traj_Accel_Limits:
//					memcpy(&data, &odrive_set->traj_accel_limit, 4);
//					memcpy(&tmp_word, &odrive_set->traj_decel_limit, 4);
//					data[4] = tmp_word[0];
//					data[5] = tmp_word[1];
//					data[6] = tmp_word[2];
//					data[7] = tmp_word[3];
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Set_Traj_Inertia:
//					memcpy(&data, &odrive_set->traj_a_per_css, 4);
//					FDCAN_TX_Header.TxFrameType = FDCAN_DATA_FRAME;
//					FDCAN_TX_Header.DataLength = 4;
//					break;
//			case Get_IQ:
//					/* TODO: Implement */
//					break;
//			case Get_Sensorless_Estimates:
//					/* TODO: Implement */
//					break;
//			case Reboot_ODrive:
//					FDCAN_TX_Header.TxFrameType = FDCAN_REMOTE_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Get_Vbus_Voltage:
//					FDCAN_TX_Header.TxFrameType = FDCAN_REMOTE_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case Clear_Errors:
//					FDCAN_TX_Header.TxFrameType = FDCAN_REMOTE_FRAME;
//					FDCAN_TX_Header.DataLength = 0;
//					break;
//			case CANOpen_Heartbeat_Message:
//					/* TODO: Implement */
//					break;
//			default:
//					break;
//			}

//			if (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0)
//			{
//					HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &FDCAN_TX_Header, data);
//			}

//			return 1;
//	}
//	else
//	{
//			return can_error;
//	}
//}
