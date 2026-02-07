/*
 * GetData.h
 *
 *  Created on: Mar 17, 2023
 *      Author: 25477
 */

#ifndef GETDATA_GETDATA_H_
#define GETDATA_GETDATA_H_
#define PRO_SIZE 11

#include "stdint.h"

struct Acc{
	float X_acc;
	float Y_acc;
	float Z_acc;
	float tem;
};
struct AngVel{
	float X_angvel;
	float Y_angvel;
	float Z_angvel;
	float tem;
};
struct Ang{
	float X_angle;
	float Y_angle;
	float Z_angle;
	float tem;
};
struct Mag{
	float X_mag;
	float Y_mag;
	float Z_mag;
	float tem;
};

typedef struct
{
	float Yaw_angle;
	float Yaw_angvel;
}Yaw_Param;

typedef struct key_state_
{
	unsigned int key_now;                           
  unsigned int key_last;
	unsigned int now_position;
	unsigned int flag;
}key_state_Def;

void DataChange(void);
void Filter_Acc_(void);
int Trans_All(struct Ang* Angle,struct Acc* Vector,int Sequence);
void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az);
void StartSetAcc(void);
void StopSetAcc(void);
void UnlockAcc(void);
void Angle_JiaoZhun(void);
void Filter_Angle_(void);
void Accilimeter_JiaoZhun(void);
void Filter_AngVel_(void);

#endif /* GETDATA_GETDATA_H_ */
