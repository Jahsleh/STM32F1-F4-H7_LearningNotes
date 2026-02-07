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
float Accilimeter_Cali[2] = {0,0};
extern struct Ang angle;
extern struct Acc acclimeter;
extern struct Acc AngVel;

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
	float Sum[2] = {0,0};
	for(i = 0;i<100;i++)
	{
		DataChange();
		Sum[0] += acc1.X_acc;
		Sum[1] += acc1.Y_acc;
	}
	Accilimeter_Cali[0] = Sum[0]/100;
	Accilimeter_Cali[1] = Sum[1]/100;
//	Angle_Cali[0] = BaoLiu_SanWeiShu(Angle_Cali[0]);
//	Angle_Cali[1] = BaoLiu_SanWeiShu(Angle_Cali[1]);	
	printf("X轴：%f,Y轴：%f\n",Accilimeter_Cali[0],Accilimeter_Cali[1]);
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
	
	Trans_All(&angle,&acclimeter,321);	
	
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
	
	AngVel.X_acc = KalmanFilter_x_acc(AngVel.X_acc,KALMAN_Q,KALMAN_R);
	AngVel.Y_acc = KalmanFilter_y_acc(AngVel.Y_acc,KALMAN_Q,KALMAN_R);
	AngVel.Z_acc = KalmanFilter_z_acc(AngVel.Z_acc,KALMAN_Q,KALMAN_R);		
	
	Trans_All(&angle,&AngVel,321);		
//	printf("重力加速度初始:%f,%f,%f\n",(acc1.X_acc),(acc1.Y_acc),acc1.Z_acc);

}




float AngX,AngY,AngZ;
//   快速求平方根倒数
float Q_rsqrt(float number)
{
	long i;
	float x2, y;
	const float threehalfs = 1.5F;
 
	x2 = number * 0.5F;
	y  = number;
	i  = * ( long * ) &y;                      
	i  = 0x5f3759df - ( i >> 1 );               
	y  = * ( float * ) &i;
	y  = y * ( threehalfs - ( x2 * y * y ) );   // 1st iteration （第一次牛顿迭代）
	return y;
} 
//  求float型数据绝对值
float FL_ABS(float x)
{
   if(x < 0)  return -x;
	 else return x; 
}
/*   采用三角函数的泰勒展开式 求近似值*/
float COS(float x)
{
	float result;
  result = 1 - x * x/2;
	return result; 
}

float SIN(float y)
{
	float result;
  result = y - y * y * y /6;
	return result; 
}
/***********************************************
  * @brief  可变增益自适应参数
  * @param  None
  * @retval None
************************************************/
float VariableParameter(float error)
{
	float  result = 0;
	
	if(error < 0)
	{
	   error = -error;
	}
  if(error >0.8f)
	{
	   error = 0.8f;
	}
	result = 1 - 1.28f * error;
	if(result < 0)
	{
	   result = 0;
	}
	return result;
}
/*************************************/
#define RtA 		57.324841f		//  180/3.1415  角度制 转化为弧度制		
#define AtR    	0.0174533f		//  1/RtA             RtA倒数	
float qa0, qa1, qa2, qa3;
#define Kp 0.8f                        // proportional gain governs rate of convergence to accelerometer/magnetometer
#define Ki 0.0015f                     // integral gain governs rate of convergence of gyroscope biases
#define halfT 0.02f                 // 采样周期的一半  本程序 2.5MS 采集一次  所以 halfT是1.25MS
float q0 = 1, q1 = 0, q2 = 0, q3 = 0;    // quaternion elements representing the estimated orientation
float exInt = 0, eyInt = 0, ezInt = 0;    // scaled integral error
void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az)
{
  float norm;
	int16_t Xr,Yr;
  float vx, vy, vz;// wx, wy, wz;
  float ex, ey, ez;

  // 先把这些用得到的值算好
  float q0q0 = q0*q0;
  float q0q1 = q0*q1;
  float q0q2 = q0*q2;
  //  float q0q3 = q0*q3;//
  float q1q1 = q1*q1;
  //  float q1q2 = q1*q2;//
  float q1q3 = q1*q3;
  float q2q2 = q2*q2;
  float q2q3 = q2*q3;
  float q3q3 = q3*q3;
	
	if(ax*ay*az==0)
 		return;
		
  norm = Q_rsqrt(ax*ax + ay*ay + az*az);       //acc数据归一化
  ax = ax *norm;
  ay = ay * norm;
  az = az * norm;

  // estimated direction of gravity and flux (v and w)              估计重力方向和流量/变迁
  vx = 2*(q1q3 - q0q2);												//四元素中xyz的表示
  vy = 2*(q0q1 + q2q3);
  vz = q0q0 - q1q1 - q2q2 + q3q3 ;

  // error is sum of cross product between reference direction of fields and direction measured by sensors
  ex = (ay*vz - az*vy) ;                           					 //向量外积在相减得到差分就是误差
  ey = (az*vx - ax*vz) ;
  ez = (ax*vy - ay*vx) ;

  exInt = exInt + VariableParameter(ex) * ex * Ki;								  //对误差进行积分
  eyInt = eyInt + VariableParameter(ey) * ey * Ki;
  ezInt = ezInt + VariableParameter(ez) * ez * Ki;
// adjusted gyroscope measurements

  gx = gx + Kp *  VariableParameter(ex) * ex + exInt;	
	gy = gy + Kp *  VariableParameter(ey) * ey + eyInt;	
	gz = gz + Kp *  VariableParameter(ez) * ez + ezInt;	
  								
  // integrate quaternion rate and normalise						   //四元素的微分方程
  q0 = q0 + (-q1*gx - q2*gy - q3*gz)*halfT;
  q1 = q1 + (q0*gx + q2*gz - q3*gy)*halfT;
  q2 = q2 + (q0*gy - q1*gz + q3*gx)*halfT;
  q3 = q3 + (q0*gz + q1*gy - q2*gx)*halfT;

  // normalise quaternion
  norm = Q_rsqrt(q0q0 + q1q1 + q2q2 + q3q3);
  q0 = q0 * norm;
  q1 = q1 * norm;
  q2 = q2 * norm;
  q3 = q3 * norm;

  qa0 = q0;
  qa1 = q1;
  qa2 = q2;
  qa3 = q3;
	
  AngX = atan2(2*q2q3 + 2*q0q1, -2*q1q1 - 2*q2q2 + 1); // roll
	AngY = asin(-2*q1q3 + 2*q0q2); // pitch
	
	/*          关于地磁如何进行倾角补偿                       */    
	/*参考  http://baike.baidu.com/view/1239157.htm?fr=aladdin */
	
	Xr = mag1.X_mag * COS(AngY/AtR) + mag1.Y_mag * SIN(-AngY/AtR) * SIN(-AngX/AtR) - mag1.Z_mag * COS(AngX/AtR) * SIN(-AngY/AtR);
	Yr = mag1.Y_mag * COS(AngX/AtR) + mag1.Z_mag * SIN(-AngX/AtR);
	
	AngZ = atan2((double)Yr,(double)Xr) * RtA; // yaw 
	AngX *= RtA;
	AngY *= RtA;

	printf("四元数计算的角度：%f,%f,%f\n",AngX,AngY,AngZ);
}
