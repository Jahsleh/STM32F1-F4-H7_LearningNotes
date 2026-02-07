#include "Step_Motor_Control.h"
#include "can_filter.h"
#include "math.h"
#include "changeuart.h"
#include "Filter.h"

Step_Motor Tx_Pack_Can;
CAN_TxHeaderTypeDef TxHeader;

Fk_ Chassis_Speed;
Fk_ Chassis_Odem;
Trans_Param Odem;
//Ang ang1;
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

int Speed_Control(uint8_t ID,int16_t Speed,uint8_t ACC)
{
	uint8_t Pack_[5];
	
	if(Speed >= 0)
	{
		Speed = Speed;
	}
	else if(Speed < 0)
	{
		Speed = -Speed;
		Speed = Speed + 0x1000;
	}
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 5;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0xF6;
	Pack_[1] = (uint8_t)(Speed>>8)&0xff;
	Pack_[2] = (uint8_t)Speed;
	Pack_[3] = ACC;
	Pack_[4] = 0x6B;
	
	HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box);
	while((Tx_Pack_Can.Motor_State != 0x02 && Tx_Pack_Can.Motor_ID != ID) || (Tx_Pack_Can.Motor_State != 0xEE && Tx_Pack_Can.Motor_ID != ID))
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;
	return HAL_OK;
	
//	if(HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

int Position_Control(uint8_t ID,int16_t Speed,int32_t Pos,uint8_t ACC)
{
	uint8_t Pack_[8];
	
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
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 8;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0xFD;
	Pack_[1] = (uint8_t)(Speed>>8)&0xff;
	Pack_[2] = (uint8_t)Speed;
	Pack_[3] = ACC;
	Pack_[4] = (uint8_t)(Pos>>16)&0xff;
	Pack_[5] = (uint8_t)(Pos>>8)&0xff;
	Pack_[6] = (uint8_t)Pos;
	Pack_[7] = 0x6B;

	HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box);
	while((Tx_Pack_Can.Motor_State != 0x9F && Tx_Pack_Can.Motor_ID != ID) || (Tx_Pack_Can.Motor_State != 0xEE && Tx_Pack_Can.Motor_ID != ID))
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;
	return HAL_OK;
	
//	if(HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

int Get_Real_Position(uint8_t ID)
{
	uint8_t Pack_[2];
	
	TxHeader.StdId = ID;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 2;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0x36;
	Pack_[1] = 0x6B;
	
	HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box);
	while(Tx_Pack_Can.Motor_State != 0x36 && Tx_Pack_Can.Motor_ID != ID)
	{
		HAL_Delay(1);
	}
	Tx_Pack_Can.Motor_State  = 0;
	Tx_Pack_Can.Motor_ID = 0;
	return HAL_OK;	
	
//	if(HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
//		return HAL_ERROR;
//	return HAL_OK;	
}

void Get_Chassis_FK_Odem_DuoLun(void)
{
	Get_Real_Position(1);
	Get_Real_Position(2);
	
	Chassis_Odem.Center = (R_Wheel)*(-Tx_Pack_Can.Motor_Pos[1])*2*Pi;
	Chassis_Odem.Omega_ = (-Tx_Pack_Can.Motor_Pos[0])*2*Pi*Rad_2_Angle;
}

void Get_Chassis_FK_Odem(void)
{
	Get_Real_Position(1);
	Get_Real_Position(2);
//	printf("步进电机位置%f,%f\n",Tx_Pack_Can.Motor_Pos[0],Tx_Pack_Can.Motor_Pos[1]);
	
	/*正运动学解算里程计*/			
	Chassis_Odem.Right = Tx_Pack_Can.Motor_Pos[0]*R_Wheel*2*Pi;
	Chassis_Odem.Left = -Tx_Pack_Can.Motor_Pos[1]*R_Wheel*2*Pi;
	Chassis_Odem.X_ = (R_Wheel/2)*(-Tx_Pack_Can.Motor_Pos[0]+Tx_Pack_Can.Motor_Pos[1])*2*Pi*cos(JY901_data.angle.angle[2]*Angle_2_Rad);  //位置m/s
	Chassis_Odem.Y_ = (R_Wheel/2)*(-Tx_Pack_Can.Motor_Pos[0]+Tx_Pack_Can.Motor_Pos[1])*2*Pi*sin(JY901_data.angle.angle[2]*Angle_2_Rad);
	Chassis_Odem.Omega_ = (R_Wheel/(L))*(-Tx_Pack_Can.Motor_Pos[0]-Tx_Pack_Can.Motor_Pos[1])*2*Pi*Rad_2_Angle;//角度rad/s
	Chassis_Odem.Center = (R_Wheel/2)*(-Tx_Pack_Can.Motor_Pos[0]+Tx_Pack_Can.Motor_Pos[1])*2*Pi;
//	Chassis_Odem.Center = BaoLiu_SanWeiShu(Chassis_Odem.Center);
//	Odem.X_acc = Chassis_Odem.X_;
//	Odem.Y_acc = Chassis_Odem.Y_;
//	Odem.Z_acc = 0;
//	ang1.X_angle = JY901_data.angle.angle[0];
//	ang1.Y_angle = JY901_data.angle.angle[1];
//	ang1.Z_angle = JY901_data.angle.angle[2];
//	Trans_All(&ang1,&Odem,321);
//	Chassis_Odem.X_ = Odem.X_acc;
//	Chassis_Odem.Y_ = Odem.Y_acc;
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

static float Last_Pos[4] = {0},x_pos = 0,y_pos = 0,theta_ = 0;;
void Get_Chassis_FK_Speed(void)
{
	float Pos_diff[4];
	
	Get_Real_Position(1);
	Get_Real_Position(2);
	
	Pos_diff[0] = (Tx_Pack_Can.Motor_Pos[0])-Last_Pos[0];
	Pos_diff[1] = (Tx_Pack_Can.Motor_Pos[1])-Last_Pos[1];

	Last_Pos[0] = Tx_Pack_Can.Motor_Pos[0];
	Last_Pos[1] = Tx_Pack_Can.Motor_Pos[1];
//	printf("%f,%f\n",Pos_diff[0],Pos_diff[1]);		
	
	Tx_Pack_Can.Motor_Speed[0] = (Pos_diff[0]/0.1f)*2*Pi;  //角速度deg/s
	Tx_Pack_Can.Motor_Speed[1] = (Pos_diff[1]/0.1f)*2*Pi;
//	printf("步进电机转速%f,%f\n",Tx_Pack_Can.Motor_Speed[0],Tx_Pack_Can.Motor_Speed[1]);
	
	/*正运动学解算速度*/			
	Chassis_Speed.X_ = ((R_Wheel/2)*(-Tx_Pack_Can.Motor_Speed[0]+Tx_Pack_Can.Motor_Speed[1]))*cos(JY901_data.angle.angle[2]*Angle_2_Rad);  //线速度m/s
	Chassis_Speed.Y_ = ((R_Wheel/2)*(-Tx_Pack_Can.Motor_Speed[0]+Tx_Pack_Can.Motor_Speed[1]))*sin(JY901_data.angle.angle[2]*Angle_2_Rad);
	Chassis_Speed.Omega_ = (R_Wheel/(L))*(-Tx_Pack_Can.Motor_Speed[0]-Tx_Pack_Can.Motor_Speed[1])*Rad_2_Angle;//角速度rad/s
	Chassis_Speed.Center = (R_Wheel/2)*(-Tx_Pack_Can.Motor_Speed[0]+Tx_Pack_Can.Motor_Speed[1]);
	
	x_pos = x_pos + Chassis_Speed.X_*0.1f;
	y_pos = y_pos + Chassis_Speed.Y_*0.1f;
	theta_ = theta_ + Chassis_Speed.Omega_*0.1f;
	Chassis_Odem.X_ = x_pos;
	Chassis_Odem.Y_ = y_pos;
	Chassis_Odem.Omega_ = theta_;
//	if(fabs(Chassis_Odem.X_)< 0.01)Chassis_Odem.X_ = 0;
//	if(fabs(Chassis_Odem.Y_)< 0.01)Chassis_Odem.Y_ = 0;		
//	if(fabs(Chassis_Odem.Omega_)< 0.01)Chassis_Odem.Omega_ = 0;	
	/*	
	Chssis_vel.X_acc = Chassis_Speed.X_;
	Chssis_vel.Y_acc = Chassis_Speed.Y_;
	Chssis_vel.Z_acc = 0;
	Trans_All(&angle,&Chssis_vel,321);
	Chassis_Speed.X_ = Chssis_vel.X_acc;
	Chassis_Speed.Y_ = Chssis_vel.Y_acc;
	
	if(fabs(Chassis_Speed.X_ )< 0.001)Chassis_Speed.X_ = 0;
	if(fabs(Chassis_Speed.Y_ )< 0.001)Chassis_Speed.Y_ = 0;		
	if(fabs(Chassis_Speed.Omega_ )< 0.001)Chassis_Speed.Omega_ = 0;
	
	Chassis_Speed.X_ = KalmanFilter_Chassis_Speed_Vx(Chassis_Speed.X_,0.1,1);
	Chassis_Speed.Y_ = KalmanFilter_Chassis_Speed_Vy(Chassis_Speed.Y_,0.1,1);
	Chassis_Speed.Omega_ = KalmanFilter_Chassis_Speed_W(Chassis_Speed.Omega_,0.1,1);
	
	Chassis_Speed.X_ = BaoLiu_SanWeiShu(Chassis.X_Speed);
	Chassis_Speed.Y_ = BaoLiu_SanWeiShu(Chassis.Y_Speed);
	Chassis_Speed.Omega_ = BaoLiu_SanWeiShu(Chassis_Speed.Omega_);
	*/
//	printf("正运动学解算速度%f,%f,%f\n",Chassis_Speed.X_,Chassis_Speed.Y_,Chassis_Speed.Omega_);	
	printf("正运动学解算位姿%f,%f,%f\n",x_pos,y_pos,theta_);	
}
float Error[3],V_Center,W_Center,Error_Sum = 0,pre_Error = 0,JuLi = 0,tehtr;
void Trajectory_Tracking_PID(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	Error[0] = sqrt((Pos_Pose->X)*(Pos_Pose->X)+(Pos_Pose->Y)*(Pos_Pose->Y));
	Error[1] = sqrt((Pos->X_)*(Pos->X_)+(Pos->Y_)*(Pos->Y_));
	Error[2] = atan2(Pos_Pose->Y,Pos_Pose->X)*Rad_2_Angle - *yaw;
	
	if(Error[2] > 180)Error[2] = Error[2] - 360;
	else if(Error[2] < -180)Error[2] = Error[2] + 360;
	
	JuLi = Error[0] - Error[1];
//	Error_Sum += JuLi;
//	if(Error_Sum > 50)Error_Sum = 50;	
//	if(Error_Sum < -50)Error_Sum = 50;	
	
//	printf("%f,%f\n",Pos_Pose->X,Pos->X_);
	
	V_Center = pid_traj.Kp*JuLi+pid_traj.Ki*Error_Sum+pid_traj.Kd*(JuLi-pre_Error);
	W_Center = 0;//pid_traj.Kp*Error[2];
	pre_Error = JuLi;
	
	pid_traj.Vr = V_Center + (W_Center*L)/2;
	pid_traj.Vl = V_Center - (W_Center*L)/2;
	if(pid_traj.Vr > 400)pid_traj.Vr = 400;
	else if(pid_traj.Vr < -400)pid_traj.Vr = -400;
	if(pid_traj.Vl > 400)pid_traj.Vl = 400;
	else if(pid_traj.Vl < -400)pid_traj.Vl = -400;	
}

static float Error_Yaw = 0;
void Trajectory_Tracking_PID_New(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
//	*yaw = (*yaw)*0.75+Pos->Omega_*0.25;
	float vr,vl;
	
	Error[0] = Pos_Pose->S;
	Error[1] = Pos->Center;
	Error[2] = Pos_Pose->Yaw_ - *yaw;
	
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
	
	V_Center = pid_traj.Kp*JuLi;//+pid_traj.Ki*Error_Sum;//+pid_traj.Kd*(Error[2]-pre_Error);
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

void Trajectory_Tracking_PID_New_V1(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
//	*yaw = (*yaw)*0.6+Pos->Omega_*0.4;
	float vr,vl;
	
	Error[0] = 80*(Pos_Pose->S - Pos->Right);
	Error[1] = 80*(Pos_Pose->S - Pos->Left);
	Error[2] = Pos_Pose->Yaw_ - *yaw;
	
	if(Error[2] > 180)Error[2] = Error[2] - 360;
	else if(Error[2] < -180)Error[2] = Error[2] + 360;
	
//	JuLi = Error[0] - Error[1];
//	Error_Sum += JuLi;
//	if(Error_Sum > 50)Error_Sum = 50;	
//	if(Error_Sum < -50)Error_Sum = 50;	
	
	Error_Yaw += Error[2];
	if(Error_Yaw > 50)Error_Yaw = 50;	
	if(Error_Yaw < -50)Error_Yaw = 50;		
	
//	printf("%f,%f\n",Pos_Pose->S,Pos->Center);
//	printf("%f,%f\n",Pos_Pose->Yaw_,*yaw);
	
//	V_Center = pid_traj.Kp*JuLi+pid_traj.Ki*Error_Sum+pid_traj.Kd*(JuLi-pre_Error);
	W_Center = -12*Error[2];//+pid_traj.Ki*Error_Yaw;
//	pre_Error = JuLi;
	
	vr = Error[0] + (W_Center*L)/2;;
	vl = Error[1] - (W_Center*L)/2;;
	pid_traj.Vr = -Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = Minos_Pilos_SiShiWuRu(&vl);
	
//	printf("PID输出：%d,%d\n",pid_traj.Vr,pid_traj.Vl);	
}

void Trajectory_Tracking_PID_DuoLun(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	float v_ZhuanXiang,v_QuDong;	
	
	Error[0] = Pos_Pose->S;
	Error[1] = Pos->Center;
	Error[2] = Pos_Pose->Yaw_ - *yaw;
	
	if(Error[2] > 180)Error[2] = Error[2] - 360;
	else if(Error[2] < -180)Error[2] = Error[2] + 360;
	
	JuLi = Error[0] - Error[1];		
	
//	printf("位置：%f,%f\n",Pos_Pose->S,Pos->Center);
//	printf("姿态：%f,%f\n",Pos_Pose->Yaw_,*yaw);
	
	V_Center = pid_traj.Kp*JuLi;
	W_Center = 0.1*Error[2];

	v_QuDong = V_Center;
	v_ZhuanXiang = W_Center;
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&v_ZhuanXiang);
	pid_traj.Vl = -Minos_Pilos_SiShiWuRu(&v_QuDong);	
}

int CAN_Test(void)
{
	uint8_t Pack_[8];
	
	TxHeader.StdId = 0x10;                      //32位ID
	TxHeader.IDE = CAN_ID_STD;                //标准ID
	TxHeader.RTR = CAN_RTR_DATA;              //数据帧
	TxHeader.DLC = 8;                         //数据长度                    
	uint32_t Send_mail_box = 0;
	
	Pack_[0] = 0x36;
	Pack_[1] = 0x6B;
	Pack_[2] = 0x36;
	Pack_[3] = 0x6B;
	Pack_[4] = 0x36;
	Pack_[5] = 0x6B;
	Pack_[6] = 0x36;
	Pack_[7] = 0x6B;	
	
	if(HAL_CAN_AddTxMessage(&hcan,&TxHeader,Pack_,&Send_mail_box) != HAL_OK)      //发送失败返回1
		return HAL_ERROR;
	return HAL_OK;	
}
extern uint16_t Tim3_flag;
Target PosPose;
void Tim3_Motor_Control(void)
{
		if(Tim3_flag == 1)
		{
//			Get_Chassis_FK_Speed();
			Get_Chassis_FK_Odem();
			Trajectory_Tracking_PID_New(&PosPose,&Chassis_Odem,&JY901_data.angle.angle[2]);
			Speed_Control(1,pid_traj.Vr,pid_traj.Acc);
			KalmanFilter_x_angle(JY901_data.angle.angle[2],KALMAN_Q,KALMAN_R);
//			Get_Chassis_FK_Speed();
			Get_Chassis_FK_Odem();
			Trajectory_Tracking_PID_New(&PosPose,&Chassis_Odem,&JY901_data.angle.angle[2]);
			Speed_Control(2,pid_traj.Vl,pid_traj.Acc);		
			Tim3_flag = 0;
		}	
}
