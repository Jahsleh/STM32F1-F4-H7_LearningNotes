#ifndef IMU_DATA_H
#define IMU_DATA_H

#include"stdint.h"
#include"math.h"

//FDlink candata
#define FRAME_HEAD 0xfc
#define FRAME_END 0xfd
#define TYPE_IMU 0x40
#define TYPE_AHRS 0x41
#define TYPE_INSGPS 0x42
#define TYPE_GROUND 0xf0
#define IMU_LEN  0x38   //56+8  8组数据
#define AHRS_LEN 0x30   //48+8  7组数据
#define INSGPS_LEN 0x42 //72+8  10组数据
#define IMU_CAN 9
#define AHRS_CAN 8
#define INSGPS_CAN 11

#define Rad_To_Angle 57.295779f

typedef struct
{
	float Gyroscope_X;
	float Gyroscope_Y;
	float Gyroscope_Z;
	float Accelerometer_X;
	float Accelerometer_Y;
	float Accelerometer_Z;
	float Magnetometer_X;
	float Magnetometer_Y;
	float Magnetometer_Z;
	float IMU_Temerature;
	float Pressure;
	float Pressure_Temerature;
	int64_t Timestamp; 
}IMU_Data_Pakage;

typedef struct
{
	float Roll_Speed;
	float Pitch_Speed;
	float Heading_Speed;
	float Roll;
	float Pitch;
	float Heading;
	float Q1,Q2,Q3,Q4;
	int64_t Time_Stamp;
}AHRS_Data_Pakage;

uint8_t Can_Hex2Dec(void);

#endif
