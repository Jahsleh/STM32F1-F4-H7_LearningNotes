#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include"stdint.h"

#ifndef HUB_MOTOR_COM_H
#define HUB_MOTOR_COM_H

#include"stdint.h"

#define AXIS0_NODE_ID (0 << 5)
#define AXIS1_NODE_ID (1 << 5)

typedef enum
{
	Axis0 = 0,
	Axis1 = 1,
}Axis_t;

typedef enum
{
	CTRL_MODE_VOLTAGE_CONTROL = 0,
	CTRL_MODE_CURRENT_CONTROL = 1,
	CTRL_MODE_VELOCITY_CONTROL = 2,
	CTRL_MODE_POSITION_CONTROL = 3
} ControlMode_t;

typedef enum
{
	AXIS_STATE_UNDEFINED = 0,                  //<! 将陷入闲置状态
	AXIS_STATE_IDLE = 1,                       //<! 禁用 PWM 并且什么也不做
	AXIS_STATE_STARTUP_SEQUENCE = 2,           //<! 实际顺序由 config.startup_... 标志定义
	AXIS_STATE_FULL_CALIBRATION_SEQUENCE = 3,  //<! 运行所有校准程序，然后空闲
	AXIS_STATE_MOTOR_CALIBRATION = 4,          //<! 运行电机校准
	AXIS_STATE_SENSORLESS_CONTROL = 5,         //<! 运行无传感器控制
	AXIS_STATE_ENCODER_INDEX_SEARCH = 6,       //<! 运行编码器索引搜索
	AXIS_STATE_ENCODER_OFFSET_CALIBRATION = 7, //<! 运行编码器偏移校准
	AXIS_STATE_CLOSED_LOOP_CONTROL = 8,        //<! 运行闭环控制
	AXIS_STATE_LOCKIN_SPIN = 9,                //<! 运行锁定自旋
	AXIS_STATE_ENCODER_DIR_FIND = 10,
	AXIS_STATE_HOMING = 11, 									 //<! 运行轴归位功能
} State_t;

typedef enum
{
	CANOpen_NMT_Message = 0x000,
	ODrive_Heartbeat_Message,
	ODrive_Estop_Message,
	Get_Motor_Error,
	Get_Encoder_Error,
	Get_Sensorless_Error,
	Set_Axis_Node_ID,
	Set_Axis_Requested_State,
	Set_Axis_Startup_Config,
	Get_Encoder_Estimates,
	Get_Encoder_Count,
	Set_Controller_Modes,
	Set_Input_Pos,
	Set_Input_Vel,
	Set_Input_Torque,
	Set_Limits,
	Start_Anticogging,
	Set_Traj_Vel_Limit,
	Set_Traj_Accel_Limits,
	Set_Traj_Inertia,
	Get_IQ,
	Get_Sensorless_Estimates,
	Reboot_ODrive,
	Get_Vbus_Voltage,
	Clear_Errors,
	Set_Linear_Count,
	Set_Position_Gain,
	Set_Vel_Gains,
	CANOpen_Heartbeat_Message = 0x700,
}Odrive_CMD_ID;

typedef struct
{
    uint32_t axis_error;
    uint32_t axis_current_state;
    uint32_t motor_error;
    uint32_t encoder_error;
    uint32_t sensorless_error;
    float encoder_pos_estimate;
    float encoder_vel_estimate;
    int32_t encoder_shadow_count;
    int32_t encoder_cpr_count;
    float iq_setpoint;
    float iq_measured;
    float sensorless_pos_estimate;
    float sensorless_vel_estimate;
} OdriveAxisGetState_t;

typedef struct
{
    uint16_t axis_node_id;
    uint32_t requested_state;
    int32_t control_mode;
    int32_t input_mode;
    int16_t vel_ff;
    int16_t current_ff;
    int32_t input_pos;
    int32_t input_vel;
    int32_t input_current;
    float vel_limit;
    float traj_vel_limit;
    float traj_accel_limit;
    float traj_decel_limit;
    float traj_a_per_css;
} OdriveAxisSetState_t;

typedef struct 
{
    float vbus_voltage;
} OdriveState_t;

typedef struct
{
    uint16_t id; // 11-bit max is 0x7ff, 29-bit max is 0x1FFFFFFF
    uint8_t rtr;
    uint8_t len;
    uint8_t buf[8];
} CanMessage_t;

typedef union
{
	uint8_t data_can[8];
	int32_t data_input;
}Hub_Motor_Pakage;

void Hub_Motor_TX_Mes(uint16_t Node_ID,uint16_t CMD_ID,uint8_t Len,int64_t Input);
uint8_t odrive_handle_msg(CanMessage_t *msg);
uint8_t odrive_fdcan_write(Axis_t axis, Odrive_CMD_ID msg);
#endif


#endif
