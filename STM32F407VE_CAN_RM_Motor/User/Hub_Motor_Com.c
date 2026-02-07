#include"Hub_Motor_Com.h"
#include"can_filter.h"
#include"string.h"

extern CAN_TxHeaderTypeDef CAN_TX_Header;
Hub_Motor_Pakage Message_TX;

OdriveState_t odrive_state;
OdriveAxisSetState_t odrive_set_axis0;
OdriveAxisGetState_t odrive_get_axis0;
OdriveAxisSetState_t odrive_set_axis1;
OdriveAxisGetState_t odrive_get_axis1;

void Hub_Motor0_Set_Speed(float Set_Speed)
{
	uint32_t CAN_ID = 0x000D;
	float input_vel = Set_Speed;
	memcpy(Message_TX.data_can,&input_vel,8);
	CAN_Send_Message(&hcan1,CAN_ID,Message_TX.data_can,8);
}
void Hub_Motor2_Set_Speed(float Set_Speed)
{
	uint32_t CAN_ID = 0x020D;
	float input_vel = Set_Speed;
	memcpy(Message_TX.data_can,&input_vel,8);
	CAN_Send_Message(&hcan1,CAN_ID,Message_TX.data_can,8);
}

float Robot_LQR_Controller(AHRS_Data_Pakage* Robot_State_Now)
{
	float Motor_Speed_Last,Motor_Speed_Now;
	Motor_Speed_Now = Robot_State_Now->Roll*K1 + Robot_State_Now->Roll_Speed*K2 + Motor_Speed_Last*K4;
	if(Robot_State_Now->Pitch*Rad_To_Angle < 0.5 && Robot_State_Now->Pitch*Rad_To_Angle > -0.5) Motor_Speed_Now = 0;
	Motor_Speed_Last = Motor_Speed_Now;
	return Motor_Speed_Now;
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
int flag2 = 0;
uint8_t odrive_fdcan_write(Axis_t axis, Odrive_CMD_ID msg)
{
	CAN_TX_Header.IDE=CAN_ID_STD;                  //标准ID
	uint32_t can_error = HAL_CAN_GetError(&hcan1);
	if (can_error == HAL_CAN_ERROR_NONE)
	{
			uint8_t data[8];
			uint8_t tmp_word[4]; // TODO: Get rid of this with better mem management
			OdriveAxisSetState_t *odrive_set;
			if (axis == Axis0)
			{
					CAN_TX_Header.StdId = AXIS0_NODE_ID + msg;
					odrive_set = &odrive_set_axis0;
			}
			else if (axis == Axis1)
			{
					CAN_TX_Header.StdId = AXIS1_NODE_ID + msg;
					odrive_set = &odrive_set_axis1;
			}
			else
			{
					return -1;
			}

			switch (msg)
			{
			case ODrive_Estop_Message:
					/* TODO: Implement */
					break;
			case Get_Motor_Error:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Get_Encoder_Error:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Get_Sensorless_Error:
					/* TODO: Implement */
					break;
			case Set_Axis_Node_ID:
					/* TODO: Implement */
					break;
			case Set_Axis_Requested_State:
					memcpy(&data, &odrive_set->requested_state, 4);
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Set_Axis_Startup_Config:
					/* TODO: Implement */
					break;
			case Get_Encoder_Estimates:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Get_Encoder_Count:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Set_Controller_Modes:
					data[0] = odrive_set->control_mode;
					data[4] = odrive_set->input_mode;
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 8;
					break;
			case Set_Input_Pos:
					memcpy(&data, &odrive_set->input_pos, 4);
					data[4] = odrive_set->vel_ff & 0x00FF;
					data[5] = odrive_set->vel_ff >> 8;
					data[6] = odrive_set->current_ff & 0x00FF;
					data[7] = odrive_set->current_ff >> 8;
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 8;
					break;
			case Set_Input_Vel:
					memcpy(&data, &odrive_set->input_vel, 6);
					data[4] = odrive_set->current_ff & 0x00FF;
					data[5] = odrive_set->current_ff >> 6;
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 6;
					break;
			case Set_Input_Torque:
					memcpy(&data, &odrive_set->input_current, 4);
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Set_Limits:
					memcpy(&data, &odrive_set->vel_limit, 4);
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Start_Anticogging:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Set_Traj_Vel_Limit:
					memcpy(&data, &odrive_set->traj_vel_limit, 4);
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Set_Traj_Accel_Limits:
					memcpy(&data, &odrive_set->traj_accel_limit, 4);
					memcpy(&tmp_word, &odrive_set->traj_decel_limit, 4);
					data[4] = tmp_word[0];
					data[5] = tmp_word[1];
					data[6] = tmp_word[2];
					data[7] = tmp_word[3];
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Set_Traj_Inertia:
					memcpy(&data, &odrive_set->traj_a_per_css, 4);
					CAN_TX_Header.RTR = CAN_RTR_DATA;
					CAN_TX_Header.DLC = 4;
					break;
			case Get_IQ:
					/* TODO: Implement */
					break;
			case Get_Sensorless_Estimates:
					/* TODO: Implement */
					break;
			case Reboot_ODrive:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Get_Vbus_Voltage:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case Clear_Errors:
					CAN_TX_Header.RTR = CAN_RTR_REMOTE;
					CAN_TX_Header.DLC = 0;
					break;
			case CANOpen_Heartbeat_Message:
					/* TODO: Implement */
					break;
			default:
					break;
			}
			uint32_t Send_mail_box = 0;
			if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) > 0)
			{
					if(HAL_CAN_AddTxMessage(&hcan1, &CAN_TX_Header, data,&Send_mail_box) == HAL_OK) flag2 = 1;
			}

			return 1;
	}
	else
	{
			return can_error;
	}
}
