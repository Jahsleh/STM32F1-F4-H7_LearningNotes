#include "Chassis_Control.h"
#include "Step_Motor_Com.h"
#include "Filter.h"

Fk_Speed Chassis;
Fk_Odom Chassis_Odom;
Input LQR_Input;
extern Step_Motor_Pos_RX Rx_Pack_Pos;
int Counter = 0;

struct Acc Chssis_vel;
extern struct Acc Position;
extern struct Ang angle;

int32_t W1,W2,W3,W4;
float LQR_K[24] = {
	  2.2361    ,0.3684    ,2.2361    ,0.3684    ,2.2361    ,0.3607,
    2.2361    ,0.3684   ,-2.2361   ,-0.3684   ,-2.2361   ,-0.3607,
    2.2361    ,0.3684    ,2.2361    ,0.3684   ,-2.2361   ,-0.3607,
    2.2361    ,0.3684   ,-2.2361   ,-0.3684    ,2.2361    ,0.3607,
};

int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>127?Tr=127:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>127?Tr=127:Tr;
		Tr = -Tr;
	}
	
	return Tr;
}
static float Last_Pos[4] = {0};
void Get_Chassis_FK_Speed(void)
{
	float v1,v2,v3,v4,Pos_diff[4];
	Counter++;
	
	Step_Motor_Resive_Real_Pos(0xe1);
	Step_Motor_Resive_Real_Pos(0xe3);
	Step_Motor_Resive_Real_Pos(0xe0);
	Step_Motor_Resive_Real_Pos(0xe2);	
	
//	printf("%f,%f,%f,%f\n",Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536);
	Pos_diff[0] = (Rx_Pack_Pos.Motor_Pos[0]/65536)-Last_Pos[0];
	Pos_diff[1] = (Rx_Pack_Pos.Motor_Pos[1]/65536)-Last_Pos[1];
	Pos_diff[2] = (Rx_Pack_Pos.Motor_Pos[2]/65536)-Last_Pos[2];
	Pos_diff[3] = (Rx_Pack_Pos.Motor_Pos[3]/65536)-Last_Pos[3];

	Last_Pos[0] = Rx_Pack_Pos.Motor_Pos[0]/65536;
	Last_Pos[1] = Rx_Pack_Pos.Motor_Pos[1]/65536;
	Last_Pos[2] = Rx_Pack_Pos.Motor_Pos[2]/65536;
	Last_Pos[3] = Rx_Pack_Pos.Motor_Pos[3]/65536;
//	printf("%f,%f,%f,%f\n",Pos_diff[0],Pos_diff[1],Pos_diff[2],Pos_diff[3]);		
	
	v1 = (Pos_diff[0]/0.1f)*2*3.1416f;  //角速度rad/s
	v2 = (Pos_diff[1]/0.1f)*2*3.1416f;
	v3 = (Pos_diff[2]/0.1f)*2*3.1416f;
	v4 = (Pos_diff[3]/0.1f)*2*3.1416f;
//	printf("步进电机转速%f,%f,%f,%f\n",v1,v2,v3,v4);
		/*正运动学解算速度*/			
	Chassis.X_Speed = (R_Wheel/4)*(v1-v2-v3+v4);  //线速度m/s
	Chassis.Y_Speed = (R_Wheel/4)*(v1+v2-v3-v4);
	Chassis.Omega = (R_Wheel/4)*((v1+v2+v3+v4)/(a+b));//角速度rad/s
	
	Chssis_vel.X_acc = Chassis.X_Speed;
	Chssis_vel.Y_acc = Chassis.Y_Speed;
	Chssis_vel.Z_acc = 0;
	Trans_All(&angle,&Chssis_vel,321);
	Chassis.X_Speed = Chssis_vel.X_acc;
	Chassis.Y_Speed = Chssis_vel.Y_acc;
	
	if(fabs(Chassis.X_Speed )< 0.001)Chassis.X_Speed = 0;
	if(fabs(Chassis.Y_Speed )< 0.001)Chassis.Y_Speed = 0;		
	if(fabs(Chassis.Omega )< 0.001)Chassis.Omega = 0;
	
	Chassis.X_Speed = KalmanFilter_Chassis_Speed_Vx(Chassis.X_Speed,0.1,1);
	Chassis.Y_Speed = KalmanFilter_Chassis_Speed_Vy(Chassis.Y_Speed,0.1,1);
	Chassis.Omega = KalmanFilter_Chassis_Speed_W(Chassis.Omega,0.1,1);
	
//	Chassis.X_Speed = BaoLiu_SanWeiShu(Chassis.X_Speed);
//	Chassis.Y_Speed = BaoLiu_SanWeiShu(Chassis.Y_Speed);
//	Chassis.Omega = BaoLiu_SanWeiShu(Chassis.Omega);
//	printf("正运动学解算速度%f,%f,%f\n",Chassis.X_Speed,Chassis.Y_Speed,Chassis.Omega);	
/*
	Chassis.X_Speed = R_Wheel/4*(-W1+W2+W3-W4);
	Chassis.Y_Speed = R_Wheel/4*(W1-W2+W3-W4);
	Chassis.Omega = R_Wheel/4*((W1+W2+W3+W4)/(a+b));
*/
}

void Get_Chassis_FK_Odom(void)
{
	float Pos[4];
	
	Step_Motor_Resive_Real_Pos(0xe1);
	Step_Motor_Resive_Real_Pos(0xe3);
	Step_Motor_Resive_Real_Pos(0xe0);
	Step_Motor_Resive_Real_Pos(0xe2);	
	
//	printf("%f,%f,%f,%f\n",Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536,Rx_Pack_Pos.Motor_Pos[0]/65536);	
	
	Pos[0] = (Rx_Pack_Pos.Motor_Pos[0]/65536)*2*3.1416f;  //角度rad/s
	Pos[1] = (Rx_Pack_Pos.Motor_Pos[1]/65536)*2*3.1416f;
	Pos[2] = (Rx_Pack_Pos.Motor_Pos[2]/65536)*2*3.1416f;
	Pos[3] = (Rx_Pack_Pos.Motor_Pos[3]/65536)*2*3.1416f;
		/*正运动学解算位置*/			
	Chassis_Odom.X_ = (R_Wheel/4)*(Pos[0]-Pos[1]-Pos[2]+Pos[3]);  //线距离m
	Chassis_Odom.Y_ = (R_Wheel/4)*(Pos[0]+Pos[1]-Pos[2]-Pos[3]);
	Chassis_Odom.Rad = (R_Wheel/4)*((Pos[0]+Pos[1]+Pos[2]+Pos[3])/(a+b));//角度rad/s
	
	Position.X_acc = Chassis_Odom.X_;
	Position.Y_acc = Chassis_Odom.Y_;
	Position.Z_acc = 0;
	Trans_All(&angle,&Position,321);
	Chassis_Odom.X_ = Position.X_acc;
	Chassis_Odom.Y_ = Position.Y_acc;	
	
//	printf("地盘位置：%f,%f,%f\n",Chassis_Odom.X_,Chassis_Odom.Y_,Chassis_Odom.Rad);
//	if(fabs(Chassis.X_Speed )< 0.005)Chassis.X_Speed = 0;
//	if(fabs(Chassis.Y_Speed )< 0.005)Chassis.Y_Speed = 0;		
//	if(fabs(Chassis.Omega )< 0.005)Chassis.Omega = 0;

}

float Speed_S = 0.1;
Input* Get_Chassis_IK_Speed(float* Vx,float* Vy,float* Omega_Chassis)
{
	float v1,v2,v3,v4;
	v1 = ((*Vx) - (*Vy) + (*Omega_Chassis) * (a + b)) / R_Wheel;
	v2 = ((*Vx) + (*Vy) - (*Omega_Chassis) * (a + b)) / R_Wheel;
	v3 = ((*Vx) - (*Vy) - (*Omega_Chassis) * (a + b)) / R_Wheel;
	v4 = ((*Vx) + (*Vy) + (*Omega_Chassis) * (a + b)) / R_Wheel;
	
//	Speed_S += 0.1;
//	if(Speed_S >= 1)Speed_S = 1;
//	
//	v1 = v1*Speed_S;
//	v2 = v2*Speed_S;
//	v3 = v3*Speed_S;
//	v4 = v4*Speed_S;	
	
//	printf("%f,%f,%f,%f\n",v1,v2,v3,v4);
	
	LQR_Input.V1 = -Minos_Pilos_SiShiWuRu(&v1);
	LQR_Input.V2 = Minos_Pilos_SiShiWuRu(&v2);
	LQR_Input.V3 = Minos_Pilos_SiShiWuRu(&v3);
	LQR_Input.V4 = -Minos_Pilos_SiShiWuRu(&v4);

//	printf("%d,%d,%d,%d\n",LQR_Input.V1,LQR_Input.V2,LQR_Input.V3,LQR_Input.V4);	
	
	return &LQR_Input;
}

Input* LQR_Controller(Kalman* X_Param,Kalman* Y_Param,Yaw_Param* Z_Param,Target* Param)
{
	float Error_x_pos,Error_y_pos,Error_x_vel,Error_y_vel,Error_yaw,Error_yaw_vel;
	float M1,M2,M3,M4;
	
	Error_x_pos = Param->X_Pos - X_Param->position;
	Error_y_pos = Param->Y_Pos - Y_Param->position;
	if(fabs(Error_x_pos) < 0.01)Error_x_pos = 0;
	if(fabs(Error_y_pos) < 0.01)Error_y_pos = 0;		
//	Error_x_vel = Param->X_Vel - X_Param->vel;
//	Error_y_vel = Param->Y_Vel - Y_Param->vel;
	Error_yaw = (Param->Yaw - (Z_Param->Yaw_angle));//+180
//	Error_yaw_vel = Param->Yaw_Vel - Z_Param->Yaw_angvel;
	Error_yaw = Error_yaw*0.7f;//0.3

	M1 = -Error_yaw*LQR_K[4]+Error_x_pos*LQR_K[0]-Error_y_pos*LQR_K[2];
	M2 = -Error_yaw*LQR_K[10]+Error_x_pos*LQR_K[6]-Error_y_pos*LQR_K[8];
	M3 = -Error_yaw*LQR_K[16]+Error_x_pos*LQR_K[12]-Error_y_pos*LQR_K[14];
	M4 = -Error_yaw*LQR_K[22]+Error_x_pos*LQR_K[18]-Error_y_pos*LQR_K[20];
	
//	printf("%f,%f,%f,%f\n",M1,M2,M3,M4);
	
	float c_theta = cos(Z_Param->Yaw_angle*0.01745f);
	float s_theta = sin(Z_Param->Yaw_angle*0.01745f);
	
//	printf("%f,%f\n",c_theta,s_theta);
	
	
	float Rx = (M1*(c_theta-s_theta)+M2*(c_theta+s_theta)+M3*(c_theta-s_theta)+M4*(c_theta+s_theta));
	float Ry = (M1*(s_theta+c_theta)+M2*(s_theta-c_theta)+M3*(s_theta+c_theta)+M4*(s_theta-c_theta));
	
//	printf("%f,%f\n",Rx,Ry);	
		
	return Get_Chassis_IK_Speed(&Rx,&Ry,&Error_yaw);
}
