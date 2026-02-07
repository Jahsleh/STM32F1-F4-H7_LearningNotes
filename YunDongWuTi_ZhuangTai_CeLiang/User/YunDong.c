#include "YunDong.h"
#include "GetData.h"
#include "main.h"
#include "stdio.h"
#include "math.h"
#include "string.h"
#include "changeuart.h"

extern struct Ang angle;
extern struct Acc acclimeter;
extern struct AngVel ang_vel;
extern struct Acc acc1;
extern struct Ang ang1;
extern float Angle_Cali[3];
extern float Accilimeter_Cali[3];
extern struct Acc AngVel;
extern struct Ang angle_Jy901;
extern User_USART JY901_data;

int State_Shout = 0,Pos_flag_X = 0,Pos_flag_Y = 0,Cnt_x = 0,Cnt_y = 0,Pos_Jilu_X[20],Pos_Jilu_Y[20],count_x = 0,count_y = 0;
float X_ACC_SQRT,Y_ACC_SQRT,X_ZONG[200],Y_ZONG[200];
float Ang_vel_zong[2] = {0,0};
int Angvel_Pos_x,Angvel_Pos_y,Fang_Ge_Biao_Hao,Mian_Biao_Ji;
int ZuiZhong_Pos;
extern uint8_t Tx_ZhongDuan_Packet[12];
key_state_Def key_state;


void Yun_Dong_init(void)
{
	UnlockAcc();
	StartSetAcc();
	StopSetAcc();	
	Angle_JiaoZhun();
	Accilimeter_JiaoZhun();
	key_state.flag = 3,key_state.key_last = 1;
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
	angle_Jy901.X_angle	= JY901_data.angle.angle[0] - Accilimeter_Cali[0];
	angle_Jy901.Y_angle	= JY901_data.angle.angle[1] - Accilimeter_Cali[1];
	angle_Jy901.Z_angle	= JY901_data.angle.angle[2] - Accilimeter_Cali[2];	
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
	if(fabs(AngVel.X_acc) > 70 || fabs(AngVel.Y_acc) > 70)
	{
		Ang_vel_zong[0] += AngVel.X_acc;
		Ang_vel_zong[1] += AngVel.Y_acc;
	}	
	Vector_ = acclimeter.X_acc*acclimeter.X_acc + acclimeter.Y_acc*acclimeter.Y_acc + acclimeter.Z_acc*acclimeter.Z_acc;
	Vector = sqrt(Vector_);	
	if(Vector >= 6 && State_Shout == 0) 
	{		
		for(int i=0;i<500;i++)
		{
			Get_IMU_Data();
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
		printf("β = %f,α = %f\n",angle.X_angle,angle.Y_angle);
	}
	else if(State_Shout == 0)
	{
		printf("β = %f,α = %f\n",0.0,0.0);
	}	
}

int Measure_Cube_Fase(void)
{
	if(State_Shout == 1)
	{
		if(angle.X_angle>-1&&angle.X_angle<1 && fabs(angle.Y_angle)<4)
		{
			Fang_Ge_Biao_Hao = 1;
			printf("A面！\n");
			return Fang_Ge_Biao_Hao;
		}
		else if(angle.X_angle>88&&angle.X_angle<92)
		{
			Fang_Ge_Biao_Hao = 2;
			printf("B面！\n");
			return Fang_Ge_Biao_Hao;
		}
		else if(angle.X_angle>176||angle.X_angle<-176)
		{
			Fang_Ge_Biao_Hao = 3;
			printf("C面！\n");
			return Fang_Ge_Biao_Hao;
		}
		else if(angle.X_angle>-92&&angle.X_angle<-88 && fabs(angle.Y_angle)<4)
		{
			Fang_Ge_Biao_Hao = 4;
			printf("D面！\n");
			return Fang_Ge_Biao_Hao;
		}
		else if(angle.Y_angle>-92&&angle.Y_angle<-82)
		{
			Fang_Ge_Biao_Hao = 5;
			printf("E面！\n");
			return Fang_Ge_Biao_Hao;
		}
		else if(angle.Y_angle>80&&angle.Y_angle<100)
		{
			Fang_Ge_Biao_Hao = 6;
			printf("F面！\n");
			return Fang_Ge_Biao_Hao;
		}	
	}	
	else if(State_Shout == 0)
	{
		Fang_Ge_Biao_Hao = 0;
		printf("没面！\n");
		return Fang_Ge_Biao_Hao;
	}
}

int k1,k2;
void Measure_init_position(void)
{
	if(Pos_Jilu_X[count_x]!=0&&Pos_Jilu_Y[count_y]!=0)//第一种情况，最终坐标不含0
	{
		if(Pos_Jilu_X[count_x] >= 0&&Pos_Jilu_Y[count_y]>=0)
		{
			ZuiZhong_Pos=15-Pos_Jilu_X[count_x]-4*Pos_Jilu_Y[count_y];
		}
		if(Pos_Jilu_X[count_x] <= 0&&Pos_Jilu_Y[count_y]<=0)
		{
			ZuiZhong_Pos=-Pos_Jilu_X[count_x]-4*Pos_Jilu_Y[count_y];
		}
		if(Pos_Jilu_X[count_x] >= 0&&Pos_Jilu_Y[count_y]<=0)
		{
			ZuiZhong_Pos=3-Pos_Jilu_X[count_x]-4*Pos_Jilu_Y[count_y];
		}
		if(Pos_Jilu_X[count_x] <= 0&&Pos_Jilu_Y[count_y]>=0)
		{
			ZuiZhong_Pos=12-Pos_Jilu_X[count_x]-4*Pos_Jilu_Y[count_y];
		}
	}
	else if(Pos_Jilu_X[count_x] ==0&& Pos_Jilu_Y[count_y]==0)//第二种情况，最终坐标含两个0
	{
		for(int i=0;i<count_x;i++)
		{
			if(Pos_Jilu_X[i]<=0)
			{
				k1=k1+1;
			}
			else k1=k1;
			if(Pos_Jilu_Y[i]<=0)
			{
				k2=k2+1;
			}
			else k2=k2;
		}
		if(k1==count_x&&k2==count_x)
		{
			ZuiZhong_Pos=15;
		}
		else if(k1!=count_x&&k2==count_x)
		{
			ZuiZhong_Pos=12;
		}
		else if(k1==count_x&&k2!=count_x)
		{
			ZuiZhong_Pos=03;
		}
		else if(k1!=count_x&&k2!=count_x)
		{
			ZuiZhong_Pos=00;
		}
		k1=0,k2=0;
	}
	
	
	else if(Pos_Jilu_X[count_x] ==0 || Pos_Jilu_Y[count_y]==0)//第三种情况，最终坐标含1个0
	{
		if(Pos_Jilu_X[count_x] ==0)
		{
			for(int i=0;i<count_x;i++)
			{
				if(Pos_Jilu_X[i]>=0)
				{
					k1=k1+1;
				}
				else k1=k1;	
			}
			if(k1==count_x)
			{
				if(Pos_Jilu_Y[count_x] >0)
				{
					ZuiZhong_Pos=12-4*Pos_Jilu_Y[count_y];
				}else ZuiZhong_Pos=-4*Pos_Jilu_Y[count_y];
			}
			else if(k1!=count_x)
			{
				if(Pos_Jilu_Y[count_y] >0)
				{
					ZuiZhong_Pos=15-4*Pos_Jilu_Y[count_y];
				}else ZuiZhong_Pos=3-4*Pos_Jilu_Y[count_y];			
			}
			k1 = 0,k2 = 0;
		}
		
		if(Pos_Jilu_Y[count_y] ==0)
		{
			for(int i=0;i<count_y;i++)
			{
				if(Pos_Jilu_Y[i]>=0)
				{
					k2=k2+1;
				}
				else k2=k2;	
			}
			if(k2==count_y)
			{
				if(Pos_Jilu_X[count_x] >0)
				{
					ZuiZhong_Pos=3-Pos_Jilu_X[count_x];
				}else ZuiZhong_Pos=-Pos_Jilu_X[count_x];
			}
			else if(k2!=count_y)
			{
				if(Pos_Jilu_X[count_x] >0)
				{
					ZuiZhong_Pos=15-Pos_Jilu_X[count_x];
				}else ZuiZhong_Pos=12-Pos_Jilu_X[count_x];				
			}
			k1 = 0,k2 = 0;
		}
	}
}
void Measure_Ping_Yi(void)
{
	if(State_Shout == 1)
	{	
		if(fabs(acclimeter.X_acc) > 0.7f && Cnt_x < 200)
		{
			X_ZONG[Cnt_x] = acclimeter.X_acc;
			Cnt_x++;
		}
		else if(fabs(acclimeter.X_acc) < 0.001f)
		{
			if(X_ZONG[10] > 0.7f)
			{
				Pos_flag_X++;
				count_x++;
				Pos_Jilu_X[count_x] = Pos_flag_X;
				count_y++;
				Pos_Jilu_Y[count_y] = Pos_flag_Y;				
				memset(X_ZONG,0x00,200);
				Cnt_x = 0;			
			}
			else if(X_ZONG[10] < -0.7f)
			{
				Pos_flag_X--;
				count_x++;
				Pos_Jilu_X[count_x] = Pos_flag_X;
				count_y++;
				Pos_Jilu_Y[count_y] = Pos_flag_Y;				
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
				count_y++;
				Pos_Jilu_Y[count_y] = Pos_flag_Y;
				count_x++;
				Pos_Jilu_X[count_x] = Pos_flag_X;				
				memset(Y_ZONG,0x00,200);
				Cnt_y = 0;			
			}
			else if(Y_ZONG[10] < -0.8)
			{
				Pos_flag_Y--;
				count_y++;
				Pos_Jilu_Y[count_y] = Pos_flag_Y;
				count_x++;
				Pos_Jilu_X[count_x] = Pos_flag_X;				
				memset(Y_ZONG,0x00,200);
				Cnt_y = 0;				
			}
		}
		printf("当前坐标：%d,%d	初始位置：%d\n",Pos_flag_X,Pos_flag_Y,ZuiZhong_Pos);
		Measure_init_position();
	}
	else if(State_Shout == 0)
	{
		printf("当前坐标：%d,%d  初始位置：%d\n",0,0,0);
	}
	
}

void Measure_GunDong(void)
{
	if(State_Shout == 1)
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
		printf("表格号：%d，坐标：%d,%d\n",Fang_Ge_Biao_Hao,Angvel_Pos_x,Angvel_Pos_y);
	}
	else 
	{
		printf("表格号：%d，坐标：%d,%d\n",0,0,0);
	}
}

void DaBao_Tx_Packet(void)
{
	uint8_t ang_alpha[4],ang_beta[4];
	Tx_ZhongDuan_Packet[0] = State_Shout;
	memcpy(ang_alpha,&angle.X_angle,4);
	memcpy(ang_beta,&angle.Y_angle,4);
	Tx_ZhongDuan_Packet[1] = ang_alpha[0],Tx_ZhongDuan_Packet[2] = ang_alpha[1],Tx_ZhongDuan_Packet[3] = ang_alpha[2],Tx_ZhongDuan_Packet[4] = ang_alpha[3];
	Tx_ZhongDuan_Packet[5] = ang_beta[0],Tx_ZhongDuan_Packet[6] = ang_beta[1],Tx_ZhongDuan_Packet[7] = ang_beta[2],Tx_ZhongDuan_Packet[8] = ang_beta[3];	
	Tx_ZhongDuan_Packet[9] = Mian_Biao_Ji;
	Tx_ZhongDuan_Packet[10] = Fang_Ge_Biao_Hao;
	Tx_ZhongDuan_Packet[11] = ZuiZhong_Pos;	
}

void Motion_State(void)
{
	Shout_Down_Yawa();	//摇一摇开关
	Measure_Alpha_Beta();	//测量Alpha和Beta
	Measure_Cube_Fase();	//测量面
	Measure_Ping_Yi();	//平移求初始位置
	Measure_GunDong();
//	DaBao_Tx_Packet();
}
