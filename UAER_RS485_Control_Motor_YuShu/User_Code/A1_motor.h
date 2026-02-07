#ifndef A1_MOTOR_H
#define A1_MOTOR_H

#include "stdint.h"


#pragma pack(1)

// 发送用单个数据数据结构
typedef union{
        int32_t           L;
        uint8_t       u8[4];
       uint16_t      u16[2];
       uint32_t         u32;
          float           F;
}COMData32;

typedef struct {
	// 定义 数据包头
    unsigned char  start[2];     // 包头
	unsigned char  motorID;      // 电机ID  0,1,2,3 ...   0xBB 表示向所有电机广播（此时无返回）
	unsigned char  reserved;
}COMHead;

#pragma pack()

#pragma pack(1)

typedef struct { 
	
	   uint8_t  fan_d;       // 关节上的散热风扇转速
	   uint8_t  Fmusic;      // 电机发声频率   /64*1000   15.625f 频率分度
	   uint8_t  Hmusic;      // 电机发声强度   推荐值4  声音强度 0.1 分度  
	   uint8_t  reserved4;
	
	   uint8_t  FRGB[4];     // 足端LED 
	
}LowHzMotorCmd;

typedef struct {  // 以 4个字节一组排列 ，不然编译器会凑整
	// 定义 数据
    uint8_t  mode;        // 关节模式选择
    uint8_t  ModifyBit;   // 电机控制参数修改位
    uint8_t  ReadBit;     // 电机控制参数发送位
    uint8_t  reserved;

    COMData32  Modify;     // 电机参数修改 的数据 
    //实际给FOC的指令力矩为：
    //K_P*delta_Pos + K_W*delta_W + T
    int16_t     T;      // 期望关节的输出力矩（电机本身的力矩）x256, 7 + 8 描述
    int16_t     W;      // 期望关节速度 （电机本身的速度） x128,       8 + 7描述	
    int32_t   Pos;      // 期望关节位置 x 16384/6.2832, 14位编码器（主控0点修正，电机关节还是以编码器0点为准）

    int16_t    K_P;      // 关节刚度系数 x2048  4+11 描述
    int16_t    K_W;      // 关节速度系数 x1024  5+10 描述

    uint8_t LowHzMotorCmdIndex;     // 电机低频率控制命令的索引, 0-7, 分别代表LowHzMotorCmd中的8个字节
    uint8_t LowHzMotorCmdByte;      // 电机低频率控制命令的字节
	
     COMData32  Res[1];    // 通讯 保留字节  用于实现别的一些通讯内容
	
}MasterComdV3;   // 加上数据包的包头 和CRC 34字节

typedef struct {
	// 定义 电机控制命令数据包	
    COMHead head;    
    MasterComdV3 Mdata;
    COMData32 CRCdata;
}MasterComdDataV3;//返回数据

//Define the message to be send. 【定义发送数据】
typedef struct {
    MasterComdDataV3  motor_send_data;  //The data to be sent to motor. Details are shown in motor_msg.h【电机控制数据结构体，详见motor_msg.h】
	int hex_len;                    //The Bytes count of the message to be sent, it should be 34 for this motor【发送命令字节数, 本电机应为34】
    long long send_time;            //The time that message was sent发送该命令的时间, 微秒(us)
    //The values of motor commands 【待发送的各项数据】
    unsigned short id;              //Motor ID【电机ID】
    unsigned short mode;            //The control mode, 0:free, 5:Open loop slow turning, 10:close loop control【电机控制模式，0:空闲, 5:开环缓慢转动, 10:闭环控制】
    //The following parameters are just motor's parameters, do not concern the reducer. The real torque command to control board is:
    //【以下参数均为电机本身参数，与减速器无关。实际传递给控制板的指令力矩为：】
    //K_P*delta_Pos + K_W*delta_W + T
    float T;                        //Desired output torque of motor【期望电机本身的输出力矩（Nm）】
    float W;                        //Desired output speed of motor【期望电机本身的速度(rad/s)】
    float Pos;                      //Desired shaft position of motor【期望电机本身的位置（rad）】
    float K_P;                      //The position stiffness【电机本身的位置刚度系数】
    float K_W;                      //The speed stiffness【电机本身的速度刚度系数】
}MOTOR_send;



























#endif