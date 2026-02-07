#ifndef __IMU_H
#define	__IMU_H
/*IMU.c和IMU.h文件里有两种姿态解算方式，一个是方向余弦矩阵，另一个是四元数姿态解算方式*/
#include "math.h"
#include"stdint.h"
#include"stdio.h"

/*
*
*姿态解算所需的一些常量，有时间把它写成枚举
*两个姿态解算通用
*
*/
#define Acc_Gain 0.0004883f //加速度变成G (初始化加速度量程±16g LSBa = 2*16/65535.0)
#define Gyro_Gain 0.0609756f //角速度变成度 (初始化陀螺仪满量程±2000 LSBg = 2*2000/65535.0)
#define Gyro_Gr 0.0010641f //角速度变成弧度(3.1415/180 * LSBg)
#define G 9.80665f // m/s^2   //重力常数
#define RAD_TO_ANGLE 57.2957795f    //弧度转换到角度的公式：1弧度 = 180/PI
#define Meg_Gain 0.006f

#define K1 0.1f    //互补滤波权数（常熟）
#define	T1 0.0014012f    //积分时间常数
#define K_L_FILTER  0.4f   //低通滤波常数，越小效果越好，但是滞后也更严重

#define offset_app_0  0.9859074f   //椭球拟合算法用的常量
#define offset_app_1  0.0386250f
#define offset_app_2  -0.0227332f
#define offset_app_3  1.0839632f
#define offset_app_4  0.0634173f
#define offset_app_5  0.9413802f

#define MagOffset_x  0.7936247f   //磁力计零飘（也是用软件算出来的
#define MagOffset_y  1.2913141f
#define MagOffset_z  0.7158783f

/*
*
*下面是方向余弦矩阵姿态解算方式，可能计算量比较大，包括结构体变量以及函数，有部分结构体变量也用在了四元数数据解算里面
*
*/
typedef struct 
{
	int16_t AccData[3];   //加速度计原始数据
	int16_t GyroDate[3];  //陀螺仪原始数据
	int16_t MagData[3];   //磁力计原始数据
	float X,Y,Z,cnt,last_Z,last_X,last_Y;   //三个方向上的数据，以及前一个数据
}MPU9250_Date;

static MPU9250_Date GetDate;   //获取原始数据，并存在此结构体变量当中
static MPU9250_Date OffSet_Acc;  //校准用的结构体变量
static MPU9250_Date OffSet_Gyro;
static MPU9250_Date OffSet_Meg;
extern MPU9250_Date Real_Acc;    //真实加速度数据
extern MPU9250_Date Real_Gyro;
extern MPU9250_Date Real_Meg;
extern MPU9250_Date Angle;     //真实角度
extern MPU9250_Date Acc_Angle;   //加速度算出来的角度
extern MPU9250_Date Gyro_Angle;
extern MPU9250_Date Meg_Angle;

void OffSet_Date(MPU9250_Date* offset_acc,MPU9250_Date* offset_gyro,MPU9250_Date* offset_meg,MPU9250_Date* getdate);  //校准函数
void Low_Filter_Meg(MPU9250_Date* getdate);  //磁力计低通滤波器
void Low_Filter_Acc(MPU9250_Date* getdate);  //加速度计低通滤波器
void Get_Angle(void);    //获取角度

/*
*
*下面是四元数姿态解算函数以及三个结构体变量分别是三个方向的角度pitch，roll，yaw
*
*/
struct _angle
{
    float pitch,roll,yaw;
};


extern struct _angle angle;

void Prepare_Data(MPU9250_Date* GetDate,MPU9250_Date* OffSet_Acc,\
	MPU9250_Date* OffSet_Gyro,MPU9250_Date* Offset_Meg,MPU9250_Date* Real_Acc,\
  MPU9250_Date* Real_Gyro,MPU9250_Date* Real_Meg);  //获取角度，里面包括了数据校准，滤波，换算。只调用这个就可以
void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az,float mx, float my, float mz);  //四元数的计算，角度就在这个里面计算


#endif
