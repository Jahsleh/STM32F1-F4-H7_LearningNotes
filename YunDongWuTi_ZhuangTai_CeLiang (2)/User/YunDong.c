#include "YunDong.h"
#include "GetData.h"
#include "main.h"
#include "stdio.h"
#include "math.h"
#include "string.h"

extern struct Ang angle;
extern struct Acc acclimeter;
extern struct AngVel ang_vel;
extern struct Acc acc1;
extern struct Ang ang1;
extern float Angle_Cali[3];
extern float Accilimeter_Cali[2];
extern struct Acc AngVel;

int State_Shout = 0,Pos_flag_X = 0,Pos_flag_Y = 0,Cnt_x = 0,Cnt_y = 0;
float X_ACC_SQRT,Y_ACC_SQRT,X_ZONG[200],Y_ZONG[200];
float Ang_vel_zong[2] = {0,0};
int Angvel_Pos_x,Angvel_Pos_y,Fang_Ge_Biao_Hao;


void Yun_Dong_init(void)
{
	UnlockAcc();
	StartSetAcc();
	StopSetAcc();	
	Angle_JiaoZhun();
	HAL_Delay(2000);
	for(int i = 0;i<2000;i++)
	{
		DataChange();
		angle.X_angle = ang1.X_angle - Angle_Cali[0];
		angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
		angle.Z_angle = ang1.Z_angle - Angle_Cali[2];
		Filter_Acc_();
		Filter_AngVel_();
		HAL_Delay(1);
	}	
	printf("初始化完毕！\n");	
	printf("OFF!\n");
}

void Get_IMU_Data(void)
{
	DataChange();	
	angle.X_angle = ang1.X_angle - Angle_Cali[0];
	angle.Y_angle = ang1.Y_angle - Angle_Cali[1];
	angle.Z_angle = ang1.Z_angle - Angle_Cali[2];			
	Filter_Acc_();	
	Filter_AngVel_();
//	printf("IMU加速度:%f,%f,%f\n",(acclimeter.X_acc),(acclimeter.Y_acc),(acclimeter.Z_acc));
//	printf("IMU角度:%f,%f,%f\n",angle.X_angle,angle.Y_angle,angle.Z_angle);	
//	printf("%f,%f\n",(acclimeter.X_acc),(acclimeter.Y_acc));
//	printf("%f,%f,%f\n",AngVel.X_acc,AngVel.Y_acc,AngVel.Z_acc);
}

void Shout_Down_Yawa(void)
{
	float Vector,Vector_;
	Get_IMU_Data();
	Vector_ = acclimeter.X_acc*acclimeter.X_acc + acclimeter.Y_acc*acclimeter.Y_acc + acclimeter.Z_acc*acclimeter.Z_acc;
	Vector = sqrt(Vector_);	
	if(Vector >= 6 && State_Shout == 0) 
	{		
		for(int i=0;i<500;i++)
		{
			Get_IMU_Data();
			if(fabs(AngVel.X_acc) > 50 || fabs(AngVel.Y_acc) > 50)
			{
				Ang_vel_zong[0] += AngVel.X_acc;
				Ang_vel_zong[1] += AngVel.Y_acc;
			}			
			Vector_ = acclimeter.X_acc*acclimeter.X_acc + acclimeter.Y_acc*acclimeter.Y_acc + acclimeter.Z_acc*acclimeter.Z_acc;
			Vector = sqrt(Vector_);
			HAL_Delay(1);
		}
		if(Vector >= 6 && State_Shout == 0) 
		{
			State_Shout = 1;
			printf("ON!\n");
		}
	}
	else if(Vector >= 6 && State_Shout == 1)
	{
		for(int i=0;i<500;i++)
		{
			Get_IMU_Data();
			if(fabs(AngVel.X_acc) > 50 || fabs(AngVel.Y_acc) > 50)
			{
				Ang_vel_zong[0] += AngVel.X_acc;
				Ang_vel_zong[1] += AngVel.Y_acc;
			}			
			Vector_ = acclimeter.X_acc*acclimeter.X_acc + acclimeter.Y_acc*acclimeter.Y_acc + acclimeter.Z_acc*acclimeter.Z_acc;
			Vector = sqrt(Vector_);
			HAL_Delay(1);
		}
		if(Vector >= 6 && State_Shout == 1) 
		{
			State_Shout = 0;
			printf("OFF!\n");
		}		
	}	
}

void Measure_Alpha_Beta(void)
{
	if(State_Shout == 1)
	{
		printf("α = %f,β = %f\n",angle.X_angle,angle.Y_angle);
	}
	else if(State_Shout == 0)
	{
		printf("α = %f,β = %f\n",0.0,0.0);
	}	
}

void Measure_Cube_Fase(void)
{
	if(State_Shout == 1)
	{
		if(angle.X_angle>-1&&angle.X_angle<1 && fabs(angle.Y_angle)<4)
		{
			printf("A面！\n");
		}
		else if(angle.X_angle>88&&angle.X_angle<92)
		{
			printf("B面！\n");
		}
		else if(angle.X_angle>176||angle.X_angle<-176)
		{
			printf("C面！\n");
		}
		else if(angle.X_angle>-92&&angle.X_angle<-88 && fabs(angle.Y_angle)<4)
		{
			printf("D面！\n");
		}
		else if(angle.Y_angle>-92&&angle.Y_angle<-88)
		{
			printf("E面！\n");
		}
		else if(angle.Y_angle>80&&angle.Y_angle<100)
		{
			printf("F面！\n");
		}	
	}	
	else if(State_Shout == 0)
	{
		printf("没面子！\n");
	}
}

void Measure_Ping_Yi(void)
{
	if(fabs(acclimeter.X_acc) > 0.8f && Cnt_x < 200)
	{
		X_ZONG[Cnt_x] = acclimeter.X_acc;
		Cnt_x++;
	}
	else if(fabs(acclimeter.X_acc) < 0.001f)
	{
		if(X_ZONG[10] > 0.8f)
		{
			Pos_flag_X++;
			memset(X_ZONG,0x00,200);
			Cnt_x = 0;			
		}
		else if(X_ZONG[0] < -0.8f)
		{
			Pos_flag_X--;
			memset(X_ZONG,0x00,200);
			Cnt_x = 0;				
		}		
	}
	if(fabs(acclimeter.Y_acc) > 0.8f && Cnt_y < 200)
	{
		Y_ZONG[Cnt_y] = acclimeter.Y_acc;
		Cnt_y++;
	}	
	else if(fabs(acclimeter.Y_acc) < 0.001f)
	{
		if(Y_ZONG[10] > 0.8f)
		{
			Pos_flag_Y++;
			memset(Y_ZONG,0x00,200);
			Cnt_y = 0;			
		}
		else if(Y_ZONG[0] < -0.8f)
		{
			Pos_flag_Y--;
			memset(Y_ZONG,0x00,200);
			Cnt_y = 0;				
		}		
	}		
	printf("%d,%d\n",Pos_flag_X,Pos_flag_Y);
}

void Measure_GunDong(void)
{
	if(fabs(AngVel.X_acc) < 10 && fabs(AngVel.Y_acc) < 10)
	{
		if(fabs(Ang_vel_zong[0]) > fabs(Ang_vel_zong[1]))
		{
			if(Ang_vel_zong[0] > 0) 
			{
				Angvel_Pos_x--;
				Ang_vel_zong[0] = 0,Ang_vel_zong[1] = 0;
			}
			else if(Ang_vel_zong[0] < 0)
			{
				Angvel_Pos_x++;
				Ang_vel_zong[0] = 0,Ang_vel_zong[1] = 0;
			}
		}
		else if(fabs(Ang_vel_zong[0]) < fabs(Ang_vel_zong[1]))
		{
			if(Ang_vel_zong[1] > 0) 
			{
				Angvel_Pos_y++;
				Ang_vel_zong[0] = 0,Ang_vel_zong[1] = 0;
			}
			else if(Ang_vel_zong[1] < 0)
			{
				Angvel_Pos_y--;
				Ang_vel_zong[0] = 0,Ang_vel_zong[1] = 0;
			}			
		}
	}
	Fang_Ge_Biao_Hao = Angvel_Pos_x*4 + Angvel_Pos_y;
	printf("%d\n",Fang_Ge_Biao_Hao);
}

void Motion_State(void)
{
	Shout_Down_Yawa();	//摇一摇开关
//	Measure_Alpha_Beta();	//测量Alpha和Beta
//	Measure_Cube_Fase();	//测量面
//	Measure_Ping_Yi();	//平移求初始位置
	Measure_GunDong();
//	printf("%f,%f\n",Ang_vel_zong[0],Ang_vel_zong[1]);
}
