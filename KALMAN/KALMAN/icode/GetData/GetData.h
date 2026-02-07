/*
 * GetData.h
 *
 *  Created on: Mar 17, 2023
 *      Author: 25477
 */

#ifndef GETDATA_GETDATA_H_
#define GETDATA_GETDATA_H_
#define PRO_SIZE 11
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
 struct Acc acc1;
 struct Ang ang1;
 struct Mag mag1;
 struct AngVel angvel1;
 void DataChange(uint8_t *Buff);
#endif /* GETDATA_GETDATA_H_ */
