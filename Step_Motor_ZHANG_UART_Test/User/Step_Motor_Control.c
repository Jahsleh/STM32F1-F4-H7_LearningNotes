#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"

Step_Motor Tx_Pack_Can;

Fk_ Chassis_Speed;
Fk_ Chassis_Odem;
Trans_Param Odem;
Ang ang1;
PID_ pid_traj;

extern struct User_USART JY901_data;

int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>1000?Tr=1000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>1000?Tr=1000:Tr;
		Tr = -Tr;
	}
	
	return Tr;
}

int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC,uint8_t uart_choos)
{
	uint8_t Pack_[6];
	
	if(Speed >= 0)
	{
		Speed = Speed;
	}
	else if(Speed < 0)
	{
		Speed = -Speed;
		Speed = Speed + 0x1000;
	}
	
	Pack_[0] = ID;
	Pack_[1] = 0xF6;
	Pack_[2] = (uint8_t)(Speed>>8)&0xff;
	Pack_[3] = (uint8_t)Speed;
	Pack_[4] = ACC;
	Pack_[5] = 0x6B;
	
	if(uart_choos == 1) HAL_UART_Transmit(&huart1,Pack_,6,1);
	if(uart_choos == 2) HAL_UART_Transmit(&huart2,Pack_,6,1);
	Tx_Pack_Can.Motor_State  = 0xF6;
	Tx_Pack_Can.Motor_ID = uart_choos;
	
	return HAL_OK;
}

int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC,uint8_t uart_choos)
{
	uint8_t Pack_[9];
	
	Pos = Pos*8.89;
	if(Pos >= 0)
	{
		Pos = Pos;
	}
	else if(Pos < 0)
	{
		Pos = -Pos;
		Speed = Speed + 0x1000;
	}
	
	Pack_[0] = ID;
	Pack_[1] = 0xFD;
	Pack_[2] = (uint8_t)(Speed>>8)&0xff;
	Pack_[3] = (uint8_t)Speed;
	Pack_[4] = ACC;
	Pack_[5] = (uint8_t)(Pos>>16)&0xff;
	Pack_[6] = (uint8_t)(Pos>>8)&0xff;
	Pack_[7] = (uint8_t)Pos;
	Pack_[8] = 0x6B;

	if(uart_choos == 1) HAL_UART_Transmit(&huart1,Pack_,9,1);
	if(uart_choos == 2) HAL_UART_Transmit(&huart2,Pack_,9,1);	
	return HAL_OK;
}

int Get_Real_Position(uint8_t ID,uint8_t uart_choos)
{
	uint8_t Pack_[3];
	
	Pack_[0] = ID;
	Pack_[1] = 0x36;
	Pack_[2] = 0x6B;
	
	if(uart_choos == 1) HAL_UART_Transmit(&huart1,Pack_,3,1);
	if(uart_choos == 2) HAL_UART_Transmit(&huart2,Pack_,3,1);		
	Tx_Pack_Can.Motor_State  = 0x36;

	return HAL_OK;	
}

static float Last_Pos[4] = {0};
void Get_Chassis_FK_Odem(void)
{
	float Pos_diff[4];	
	
	Get_Real_Position(1,1);
	Get_Real_Position(1,2);
//	printf("步进电机位置%f,%f\n",Tx_Pack_Can.Motor_Pos[0],Tx_Pack_Can.Motor_Pos[1]);
	
	Pos_diff[0] = (Tx_Pack_Can.Motor_Pos[0])-Last_Pos[0];
	Pos_diff[1] = (Tx_Pack_Can.Motor_Pos[1])-Last_Pos[1];

	Last_Pos[0] = Tx_Pack_Can.Motor_Pos[0];
	Last_Pos[1] = Tx_Pack_Can.Motor_Pos[1];	
	
	/*正运动学解算里程计*/			
	Chassis_Odem.Right = Pos_diff[0]*R_Wheel*2*Pi;
	Chassis_Odem.Left = -Pos_diff[1]*R_Wheel*2*Pi;
	Chassis_Odem.Omega_ = (R_Wheel/L)*(-Tx_Pack_Can.Motor_Pos[0]-Tx_Pack_Can.Motor_Pos[1])*2*Pi*Rad_2_Angle;//角度rad/s
	Chassis_Odem.X_ = Chassis_Odem.X_ + ((R_Wheel/2)*(-Pos_diff[0]+Pos_diff[1])*2*Pi*cos(Chassis_Odem.Omega_*Angle_2_Rad));  //位置m/s
	Chassis_Odem.Y_ = Chassis_Odem.Y_ + ((R_Wheel/2)*(-Pos_diff[0]+Pos_diff[1])*2*Pi*sin(Chassis_Odem.Omega_*Angle_2_Rad));
	Chassis_Odem.Center = (R_Wheel/2)*(-Tx_Pack_Can.Motor_Pos[0]+Tx_Pack_Can.Motor_Pos[1])*2*Pi;
	/*
	if(fabs(Chassis_Odem.X_ )< 0.001)Chassis_Odem.X_ = 0;
	if(fabs(Chassis_Odem.Y_ )< 0.001)Chassis_Odem.Y_ = 0;		
	if(fabs(Chassis_Odem.Omega_ )< 0.001)Chassis_Odem.Omega_ = 0;	
	
	Chassis_Odem.X_ = KalmanFilter_Chassis_Speed_Vx(Chassis_Odem.X_,0.1,1);
	Chassis_Odem.Y_ = KalmanFilter_Chassis_Speed_Vy(Chassis_Odem.Y_,0.1,1);
	Chassis_Odem.Omega_ = KalmanFilter_Chassis_Speed_W(Chassis_Odem.Omega_,0.1,1);
	
	Chassis_Odem.X_ = BaoLiu_SanWeiShu(Chassis_Odem.X_Speed);
	Chassis_Odem.Y_ = BaoLiu_SanWeiShu(Chassis_Odem.Y_Speed);
	Chassis_Odem.Omega_ = BaoLiu_SanWeiShu(Chassis_Odem.Omega_);
	*/
//	printf("正运动学解算位姿%f,%f,%f\n",Chassis_Odem.X_,Chassis_Odem.Y_,Chassis_Odem.Omega_);	
}


float Error[3],V_Center,W_Center,Error_Sum = 0,pre_Error = 0,JuLi = 0,tehtr;
static float Error_Yaw = 0;
void Trajectory_Tracking_PID_New(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
//	*yaw = (*yaw)*0.75+Pos->Omega_*0.25;
	float vr,vl;
	
	Error[0] = Pos_Pose->S;
	Error[1] = Pos->Center;
	Error[2] = Pos_Pose->Yaw_ - Pos->Omega_;
	
//	if(Error[2] > 180)Error[2] = Error[2] - 360;
//	else if(Error[2] < -180)Error[2] = Error[2] + 360;
	
	JuLi = Error[0] - Error[1];
//	Error_Sum += JuLi;
//	if(Error_Sum > 100)Error_Sum = 100;	
//	if(Error_Sum < -100)Error_Sum = 100;	
	
	Error_Yaw += Error[2];
	if(Error_Yaw > 20)Error_Yaw = 20;	
	if(Error_Yaw < -20)Error_Yaw = 20;		
	
//	printf("位置：%f,%f\n",Pos_Pose->S,Pos->Center);
//	printf("姿态：%f,%f\n",Pos_Pose->Yaw_,Pos->Omega_);
	
	V_Center = 10;//pid_traj.Kp*JuLi;//+pid_traj.Ki*Error_Sum;//+pid_traj.Kd*(Error[2]-pre_Error);
	W_Center = 5*Error[2]+pid_traj.Ki*Error_Yaw;
	pre_Error = Error[2];
	
	if(fabs(V_Center)<=20)pid_traj.Acc = 255; 
	else pid_traj.Acc = 0; 
	vr = V_Center + (W_Center*L)/2;
	vl = V_Center - (W_Center*L)/2;
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = -Minos_Pilos_SiShiWuRu(&vl);
	
//	printf("PID输出：%d,%d\n",pid_traj.Vr,pid_traj.Vl);	
}

void Trajectory_Tracking_PID(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	float vr,vl;
	
	Error[0] = Pos_Pose->X - Pos->X_;
	Error[1] = Pos_Pose->Y - Pos->Y_;
	if(fabs(Error[0])<0.01)Error[0] = 0;
	if(fabs(Error[1])<0.01)Error[1] = 0;
	Error[2] = atan2(Error[1],Error[0]) - Pos->Omega_;
	
//	if(Error[2] > 180)Error[2] = Error[2] - 360;
//	else if(Error[2] < -180)Error[2] = Error[2] + 360;
	
	JuLi = sqrt(Error[0]*Error[0]+Error[1]*Error[1]);
	
	V_Center = pid_traj.Kp*JuLi;
	W_Center = 0;//5*Error[2];
	
//	if(fabs(V_Center)<=20)pid_traj.Acc = 255; 
//	else pid_traj.Acc = 0; 
	vr = V_Center + (W_Center*L)/2;
	vl = V_Center - (W_Center*L)/2;
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = -Minos_Pilos_SiShiWuRu(&vl);
}

void Trajectory_Tracking_PID_New_V1(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	float vr,vl;
	
	Error[0] = Pos_Pose->S;
	Error[1] = Pos->Center;
	Error[2] = Pos_Pose->Yaw_ - Pos->Omega_;
	
	JuLi = Error[0] - Error[1];

	V_Center = pid_traj.Kp*JuLi;
	W_Center = 0;//5*Error[2]+pid_traj.Ki*Error_Yaw;
	pre_Error = Error[2];
	
	if(fabs(V_Center)<=20)pid_traj.Acc = 255; 
	else pid_traj.Acc = 0; 
	vr = V_Center + (W_Center*L)/2;
	vl = V_Center - (W_Center*L)/2;
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = -Minos_Pilos_SiShiWuRu(&vl);
	
//	printf("PID输出：%d,%d\n",pid_traj.Vr,pid_traj.Vl);		
}

//void Tim3_Motor_Control(void)
//{
//		if(Tim3_flag == 1)
//		{
////			Get_Chassis_FK_Speed();
//			Get_Chassis_FK_Odem();
//			Trajectory_Tracking_PID_New(&PosPose,&Chassis_Odem,&JY901_data.angle.angle[2]);
//			Speed_Control(1,pid_traj.Vr,pid_traj.Acc);
//			KalmanFilter_x_angle(JY901_data.angle.angle[2],KALMAN_Q,KALMAN_R);
////			Get_Chassis_FK_Speed();
//			Get_Chassis_FK_Odem();
//			Trajectory_Tracking_PID_New(&PosPose,&Chassis_Odem,&JY901_data.angle.angle[2]);
//			Speed_Control(2,pid_traj.Vl,pid_traj.Acc);		
//			Tim3_flag = 0;
//		}	
//}
