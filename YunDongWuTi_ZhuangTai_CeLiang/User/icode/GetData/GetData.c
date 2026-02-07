/*
 * GetData.c
 *
 *  Created on: Mar 17, 2023
 *      Author: 25477
 */
#include "GetData.h"
#include "usart.h"
#include "string.h"
#include "Filter.h"
#include "stdio.h"
#include "math.h"
#include "changeuart.h"

struct Acc acc1;
struct Ang ang1;
struct Mag mag1;
struct AngVel angvel1;
extern uint8_t Buff[100];
uint8_t ACC[PRO_SIZE];
uint8_t ANGLE[PRO_SIZE];
uint8_t ANGVEL[PRO_SIZE];
uint8_t MAG[PRO_SIZE];
int i = 0,j=0,k=0;
char ACC_CHECK,ANGLE_CHECK,ANGVEL_CHECK,MAG_CHECK;
float Angle_Cali[3] = {0,0,0};
float Accilimeter_Cali[3] = {0,0};
extern struct Ang angle;
extern struct Acc acclimeter;
extern struct Acc AngVel;
extern struct Ang angle_Jy901;


void StartSetAcc(){

						uint8_t ucBuff[8];
	          ucBuff[0] = 0xFF;
            ucBuff[1] = 0xAA;
            ucBuff[2] = 0x01 & 0xFF;
            ucBuff[3] = 0x01 & 0xff;
            ucBuff[4] = 0x01 >> 8;
						int flag  = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
						printf("flagStart:%d\n",flag);


}
void UnlockAcc(){
						uint8_t ucBuff[8];
	          ucBuff[0] = 0xFF;
            ucBuff[1] = 0xAA;
            ucBuff[2] = 0x69 & 0xFF;
            ucBuff[3] = 0xB588 & 0xff;
            ucBuff[4] = 0xB588 >> 8;
						int flag  = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
						printf("flagUnlock:%d\n",flag);
}
void StopSetAcc(){
						uint8_t ucBuff[8];
	          ucBuff[0] = 0xFF;
            ucBuff[1] = 0xAA;
            ucBuff[2] = 0x00 & 0xFF;
            ucBuff[3] = 0x00 & 0xff;
            ucBuff[4] = 0x00 >> 8;
						int flag = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
						printf("flagStop:%d\n",flag);
}

void DataChange(void){
	
	for(i=0;i<100;i++){
		if(Buff[i] == 0x55 && Buff[i+1] == 0x51){
			for(j=0,k=i;j<PRO_SIZE;j++,k++){
				ACC[j] = Buff[k];
				ANGVEL[j] = Buff[PRO_SIZE+k];
				ANGLE[j] = Buff[PRO_SIZE*2+k];
				MAG[j] = Buff[PRO_SIZE*3+k];
			}
			break;
		}
	}
//	memset(Buff,0x00,sizeof(Buff)); //清空数组
	if(ACC[0] == 0x55 && ANGLE[0] == 0x55 && ANGVEL[0] == 0x55 && MAG[0] == 0x55){
		ACC_CHECK = ACC[0]+ACC[1]+ACC[2]+ACC[3]+ACC[4]+ACC[5]+ACC[6]+ACC[7]+ACC[8]+ACC[9];
		ANGLE_CHECK = ANGLE[0]+ANGLE[1]+ANGLE[2]+ANGLE[3]+ANGLE[4]+ANGLE[5]+ANGLE[6]+ANGLE[7]+ANGLE[8]+ANGLE[9];
		ANGVEL_CHECK = ANGVEL[0]+ANGVEL[1]+ANGVEL[2]+ANGVEL[3]+ANGVEL[4]+ANGVEL[5]+ANGVEL[6]+ANGVEL[7]+ANGVEL[8]+ANGVEL[9];
		MAG_CHECK = MAG[0]+MAG[1]+MAG[2]+MAG[3]+MAG[4]+MAG[5]+MAG[6]+MAG[7]+MAG[8]+MAG[9];
		if(ACC[1] == 0x51 && ACC[10] == ACC_CHECK){
			acc1.X_acc = (float)((short)((short)ACC[3]<<8|ACC[2]))/32768.0f*16*9.81f;	//(short)((short)ACC[3]<<8|ACC[2])
			acc1.Y_acc = (float)((short)((short)ACC[5]<<8|ACC[4]))/32768.0f*16*9.81f;
			acc1.Z_acc = (float)((short)((short)ACC[7]<<8|ACC[6]))/32768.0f*16*9.81f;
			acc1.tem = (float)((short)((short)ACC[9]<<8|ACC[8]))/100.0f;
		}
		if(ANGVEL[1] == 0x52 && ANGVEL[10] == ANGVEL_CHECK){
			angvel1.X_angvel = (float)((short)((short)ANGVEL[3]<<8|ANGVEL[2]))/32768.0f*2000;
			angvel1.Y_angvel = (float)((short)((short)ANGVEL[5]<<8|ANGVEL[4]))/32768.0f*2000;
			angvel1.Z_angvel = (float)((short)((short)ANGVEL[7]<<8|ANGVEL[6]))/32768.0f*2000;
			angvel1.tem = (float)((short)((short)ANGVEL[9]<<8|ANGVEL[8]))/100.0f;
		}
		if(ANGLE[1] == 0x53 && ANGLE[10] == ANGLE_CHECK){
			ang1.X_angle = (float)((short)((short)ANGLE[3]<<8|ANGLE[2]))/32768.0f*180;
			ang1.Y_angle = (float)((short)((short)ANGLE[5]<<8|ANGLE[4]))/32768.0f*180;
			ang1.Z_angle = (float)((short)((short)ANGLE[7]<<8|ANGLE[6]))/32768.0f*180;
			ang1.tem = (float)((short)((short)ANGLE[9]<<8|ANGLE[8]));
		}
		if(MAG[1] == 0x54 && MAG[10] == MAG_CHECK){
			mag1.X_mag = (float)(short)((short)MAG[3]<<8|MAG[2]);
			mag1.Y_mag = (float)(short)((short)MAG[5]<<8|MAG[4]);
			mag1.Z_mag = (float)(short)((short)MAG[7]<<8|MAG[6]);
			mag1.tem = (float)((short)((short)MAG[9]<<8|MAG[8]))/100.0f;
		}
	}
}

void Angle_JiaoZhun(void)
{
	int i = 0;
	float Sum[3] = {0,0,0};
	while(1)
	{
		DataChange();
		if(ang1.X_angle != 0 && ang1.Y_angle != 0) break;
		HAL_Delay(2);
	}
	for(i = 0;i<100;i++)
	{
		DataChange();
		Sum[0] += ang1.X_angle;
		Sum[1] += ang1.Y_angle;
		Sum[2] += ang1.Z_angle;
	}
	Angle_Cali[0] = Sum[0]/100;
	Angle_Cali[1] = Sum[1]/100;
	Angle_Cali[2] = Sum[2]/100;
//	Angle_Cali[0] = BaoLiu_SanWeiShu(Angle_Cali[0]);
//	Angle_Cali[1] = BaoLiu_SanWeiShu(Angle_Cali[1]);	
//	printf("X轴：%f,Y轴：%f,Z轴：%f\n",Angle_Cali[0],Angle_Cali[1],Angle_Cali[2]);
}

void Accilimeter_JiaoZhun(void)
{
	int i = 0;
	float Sum[3] = {0,0,0};
	for(i = 0;i<100;i++)
	{
		Sum[0] += JY901_data.angle.angle[0];
		Sum[1] += JY901_data.angle.angle[1];
		Sum[2] += JY901_data.angle.angle[2];
	}
	Accilimeter_Cali[0] = Sum[0]/100;
	Accilimeter_Cali[1] = Sum[1]/100;
	Accilimeter_Cali[2] = Sum[2]/100;
//	Angle_Cali[0] = BaoLiu_SanWeiShu(Angle_Cali[0]);
//	Angle_Cali[1] = BaoLiu_SanWeiShu(Angle_Cali[1]);	
//	printf("X轴：%f,Y轴：%f\n",Accilimeter_Cali[0],Accilimeter_Cali[1]);
}

void Filter_Angle_(void)
{	
	ang1.X_angle = KalmanFilter_x_angle(ang1.X_angle,KALMAN_Q,KALMAN_R);
	ang1.Y_angle = KalmanFilter_y_angle(ang1.Y_angle,KALMAN_Q,KALMAN_R);
}

void Filter_Acc_(void)
{	
/*
重力在IMU坐标系下的分量
                    (981*sin((pi*Pitch)/180))/100
-(981*cos((pi*Pitch)/180)*sin((pi*Roll)/180))/100
 (981*cos((pi*Pitch)/180)*cos((pi*Roll)/180))/100
*/
//	acc1.X_acc = acc1.X_acc - Accilimeter_Cali[0];
//	acc1.Y_acc = acc1.Y_acc - Accilimeter_Cali[1];	
	
	acclimeter.X_acc = acc1.X_acc + (981*sin(angle.Y_angle*0.01745f))/100;
	acclimeter.Y_acc = acc1.Y_acc - (981*cos(angle.Y_angle*0.01745f)*sin(angle.X_angle*0.01745f))/100;
	acclimeter.Z_acc = acc1.Z_acc - (981*cos(angle.Y_angle*0.01745f)*cos(angle.X_angle*0.01745f))/100;
	
	if(fabs(acclimeter.X_acc )< 0.1)acclimeter.X_acc = 0;
	if(fabs(acclimeter.Y_acc )< 0.1)acclimeter.Y_acc = 0;		
	
	angle.Z_angle = 0;
	Trans_All(&angle,&acclimeter,321);	
	
//	AngVel.X_acc = KalmanFilter_Chassis_Speed_Vx(acclimeter.X_acc,KALMAN_Q,KALMAN_R);
//	AngVel.Y_acc = KalmanFilter_Chassis_Speed_Vy(acclimeter.X_acc,KALMAN_Q,KALMAN_R);	
//	AngVel.Z_acc = KalmanFilter_Chassis_Speed_W(acclimeter.X_acc,KALMAN_Q,KALMAN_R);	
	
	acclimeter.X_acc = KalmanFilter_x_acc(acclimeter.X_acc,KALMAN_Q,KALMAN_R);
	acclimeter.Y_acc = KalmanFilter_y_acc(acclimeter.Y_acc,KALMAN_Q,KALMAN_R);
	acclimeter.Z_acc = KalmanFilter_z_acc(acclimeter.Z_acc,KALMAN_Q,KALMAN_R);		
//	printf("重力加速度初始:%f,%f,%f\n",(acc1.X_acc),(acc1.Y_acc),acc1.Z_acc);

}

void Filter_AngVel_(void)
{	
	AngVel.X_acc = angvel1.X_angvel;
	AngVel.Y_acc = angvel1.Y_angvel;
	AngVel.Z_acc = angvel1.Z_angvel;	
//	AngVel.X_acc = JY901_data.w.w[0];
//	AngVel.Y_acc = JY901_data.w.w[1];//angle_Jy901
//	AngVel.Z_acc = JY901_data.w.w[2];		

	Trans_All(&angle,&AngVel,321);	

	AngVel.X_acc = KalmanFilter_Chassis_Speed_Vx(AngVel.X_acc,KALMAN_Q,KALMAN_R);
	AngVel.Y_acc = KalmanFilter_Chassis_Speed_Vy(AngVel.Y_acc,KALMAN_Q,KALMAN_R);	
	AngVel.Z_acc = KalmanFilter_Chassis_Speed_W(AngVel.Z_acc,KALMAN_Q,KALMAN_R);	
}
