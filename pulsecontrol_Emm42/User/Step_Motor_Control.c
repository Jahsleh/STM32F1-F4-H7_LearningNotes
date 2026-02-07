#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"
#include "GetData.h"

#define CLK 168000000
#define Pre 168-1
#define MStep 16
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;
extern uint8_t Uart1_Rx_Buff[6];
extern struct Ang angle;

Step_Motor Tx_Pack_RS485;
Fk_ Chassis_Speed;
Fk_ Chassis_Odem;
Trans_Param Odem;
PID_ pid_traj;

/*
int speed = 3500,speed_flag = 0,count = -1;

		speed += count;
		if(speed < 100 && speed_flag == 0) 
		{
			speed_flag = 1;
			count = 1;
		}
		else if(speed > 3500 && speed_flag == 1)
		{
			speed_flag = 0;
			count = -1;
		}
*/

int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>10000?Tr=10000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>10000?Tr=10000:Tr;
		Tr = -Tr;
	}
	
	return Tr;
}

int Get_Pos_Instruction_Excution(void)
{
	while(1)
	{
		HAL_Delay(1);
//		printf("%d,%d,%d,%d,%d,%d\n",Tx_Pack_RS485.Rx_Pack[0],Tx_Pack_RS485.Rx_Pack[1],Tx_Pack_RS485.Rx_Pack[2],Tx_Pack_RS485.Rx_Pack[3],Tx_Pack_RS485.Rx_Pack[4],Tx_Pack_RS485.Rx_Pack[5]);		
		if(Tx_Pack_RS485.Rx_Pack[5] == 0x6B)
		{
			if(Tx_Pack_RS485.Rx_Pack[0] == 0x01)
			{
				Tx_Pack_RS485.Motor_Pos[0] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}		
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x02)
			{
				Tx_Pack_RS485.Motor_Pos[1] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x03)
			{
				Tx_Pack_RS485.Motor_Pos[2] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x04)
			{
				Tx_Pack_RS485.Motor_Pos[3] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x05)
			{
				Tx_Pack_RS485.Motor_Pos[4] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x06)
			{
				Tx_Pack_RS485.Motor_Pos[5] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0))))/65535.0f;
			}				
			Tx_Pack_RS485.Motor_ID = Tx_Pack_RS485.Rx_Pack[0];
			Tx_Pack_RS485.Motor_State = 0x01;
			memset(Tx_Pack_RS485.Rx_Pack,0x00,6); //清空数组
			return HAL_OK;
		}
	}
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
	Tx_Pack_RS485.Motor_State  = 0xF6;
	Tx_Pack_RS485.Motor_ID = uart_choos;
	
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
	return HAL_OK;
}

int Get_Real_Position(uint8_t ID)
{
	uint8_t Pack_[3];
	
	Pack_[0] = ID;
	Pack_[1] = 0x36;
	Pack_[2] = 0x6B;

	HAL_UART_Transmit(&huart1,Pack_,3,1);
	Get_Pos_Instruction_Excution();
	
	return HAL_OK;	
}

void ControlSpeed(uint8_t ID,float speed){//speed单位为r/s

	switch(ID)
		{
		case 1:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,1);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,0);//dir电平控制方向
			}
			float f1 = speed*MStep*(360/1.8);
			float AutoLoad1 = CLK/f1/(Pre+1)-1;
			AutoLoad1 = Minos_Pilos_SiShiWuRu(&AutoLoad1);

			__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad1/2);
			__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad1);
			break;
		case 2:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,0);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,1);//dir电平控制方向
			}
			float f2 = speed*MStep*(360/1.8);
			float AutoLoad2 = CLK/f2/(Pre+1)-1;
			AutoLoad2 = Minos_Pilos_SiShiWuRu(&AutoLoad2);

			__HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,(int)AutoLoad2/2);
			__HAL_TIM_SET_AUTORELOAD(&htim8,AutoLoad2);
		case 3:
			if(speed >0){
				speed = speed;
	//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);
			}else{
				speed = -speed;
	//			HAL_GPIO_WritePin(GPIOx, GPIO_Pin, PinState);//dir电平控制方向
			}
			float f3 = speed*MStep*(360/1.8);
			float AutoLoad3 = CLK/f3/(Pre+1)-1;
			AutoLoad3 = Minos_Pilos_SiShiWuRu(&AutoLoad3);
			
	//		__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad3/2);
	//		__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad3);
		}

}

static float Last_Pos[4] = {0},x_pos = 0,y_pos = 0,theta_ = 0;;
void Get_Chassis_FK_Speed(void)
{
	float Pos_diff[4];
	
	Get_Real_Position(1);
	Get_Real_Position(2);
	
	Pos_diff[0] = (Tx_Pack_RS485.Motor_Pos[0])-Last_Pos[0];
	Pos_diff[1] = (Tx_Pack_RS485.Motor_Pos[1])-Last_Pos[1];

	Last_Pos[0] = Tx_Pack_RS485.Motor_Pos[0];
	Last_Pos[1] = Tx_Pack_RS485.Motor_Pos[1];
//	printf("%f,%f\n",Pos_diff[0],Pos_diff[1]);		
	
	Tx_Pack_RS485.Motor_Speed[0] = (Pos_diff[0]/0.05f)*2*Pi;  //角速度rad/s
	Tx_Pack_RS485.Motor_Speed[1] = (Pos_diff[1]/0.05f)*2*Pi;
//	printf("步进电机转速%f,%f\n",Tx_Pack_RS485.Motor_Speed[0],Tx_Pack_RS485.Motor_Speed[1]);
	
	/*正运动学解算速度*/			
	Chassis_Speed.X_ = ((R_Wheel/2)*(-Tx_Pack_RS485.Motor_Speed[0]+Tx_Pack_RS485.Motor_Speed[1]))*cos(angle.Z_angle*Angle_2_Rad);  //线速度m/s
	Chassis_Speed.Y_ = ((R_Wheel/2)*(-Tx_Pack_RS485.Motor_Speed[0]+Tx_Pack_RS485.Motor_Speed[1]))*sin(angle.Z_angle*Angle_2_Rad);
	Chassis_Speed.Omega_ = (R_Wheel/(L))*(-Tx_Pack_RS485.Motor_Pos[0]-Tx_Pack_RS485.Motor_Pos[1])*Rad_2_Angle;//角度rad/s
	Chassis_Speed.Center = (R_Wheel/2)*(-Tx_Pack_RS485.Motor_Speed[0]+Tx_Pack_RS485.Motor_Speed[1]);
	Chassis_Odem.Center = (R_Wheel/2)*(-Tx_Pack_RS485.Motor_Pos[0]+Tx_Pack_RS485.Motor_Pos[1])*2*Pi;
	
	x_pos = x_pos + Chassis_Speed.X_*0.05f;
	y_pos = y_pos + Chassis_Speed.Y_*0.05f;
	theta_ = theta_ + Chassis_Speed.Omega_*0.05f;
	Chassis_Odem.X_ = x_pos;
	Chassis_Odem.Y_ = y_pos;
	Chassis_Odem.Omega_ = theta_;
	if(fabs(Chassis_Odem.X_)< 0.01)Chassis_Odem.X_ = 0;
	if(fabs(Chassis_Odem.Y_)< 0.01)Chassis_Odem.Y_ = 0;		
	if(fabs(Chassis_Speed.Omega_)< 0.01)Chassis_Odem.Omega_ = 0;	
	if(fabs(Chassis_Odem.Center)< 0.01)Chassis_Odem.Center = 0;	
	/*	
	Chssis_vel.X_acc = Chassis_Speed.X_;
	Chssis_vel.Y_acc = Chassis_Speed.Y_;
	Chssis_vel.Z_acc = 0;
	Trans_All(&angle,&Chssis_vel,321);
	Chassis_Speed.X_ = Chssis_vel.X_acc;
	Chassis_Speed.Y_ = Chssis_vel.Y_acc;
	
	Chassis_Speed.X_ = KalmanFilter_Chassis_Speed_Vx(Chassis_Speed.X_,0.1,1);
	Chassis_Speed.Y_ = KalmanFilter_Chassis_Speed_Vy(Chassis_Speed.Y_,0.1,1);
	Chassis_Speed.Omega_ = KalmanFilter_Chassis_Speed_W(Chassis_Speed.Omega_,0.1,1);		
	
	if(fabs(Chassis_Speed.X_ )< 0.001)Chassis_Speed.X_ = 0;
	if(fabs(Chassis_Speed.Y_ )< 0.001)Chassis_Speed.Y_ = 0;		
	if(fabs(Chassis_Speed.Omega_ )< 0.001)Chassis_Speed.Omega_ = 0;
	
	Chassis_Speed.X_ = BaoLiu_SanWeiShu(Chassis.X_Speed);
	Chassis_Speed.Y_ = BaoLiu_SanWeiShu(Chassis.Y_Speed);
	Chassis_Speed.Omega_ = BaoLiu_SanWeiShu(Chassis_Speed.Omega_);
	*/
//	printf("正运动学解算速度%f,%f,%f\n",Chassis_Speed.X_,Chassis_Speed.Y_,Chassis_Speed.Omega_);	
//	printf("正运动学解算位姿%f,%f\n",x_pos,y_pos);
//	printf("距离：%f\n",Chassis_Odem.Center);	
}

float Error[3],V_Center,W_Center,Error_Sum = 0,pre_Error = 0,JuLi = 0,second_ord_lim_pos = 0.5,second_ord_lim_theta = 0.1;
int velmax = 5;
void Trajectory_Tracking_PID_V1(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	float vr,v;
	float linear_dist_Pos = second_ord_lim_pos / (pid_traj.Kp_pos*pid_traj.Kp_pos);
	float linear_dist_theta = second_ord_lim_theta / (pid_traj.Kp_theta*pid_traj.Kp_theta);
	
	Error[0] = Pos_Pose->S;
	Error[1] = Pos->Center;
	
	Error[2] = Pos_Pose->Yaw_ - *yaw;
	if(Error[2] > 180)Pos_Pose->Yaw_ = Error[2] - 360;
	else if(Error[2] < -180)Pos_Pose->Yaw_ = Error[2] + 360;		
	Error[2] = fabs(Error[2])<0.4?0:Error[2];
	
	JuLi = Error[0] - Error[1];
	JuLi = fabs(JuLi)<0.003?0:JuLi;

   if (JuLi > linear_dist_Pos) {
        V_Center = sqrtf(2.0f * second_ord_lim_pos * (JuLi - (linear_dist_Pos / 2.0f)));
    } else if (JuLi < -linear_dist_Pos) {
        V_Center = -sqrtf(2.0f * second_ord_lim_pos * (-JuLi - (linear_dist_Pos / 2.0f)));
    } else {
        V_Center = JuLi * pid_traj.Kp_pos;
    }	
	
	printf("%f,%f\n",Pos_Pose->S,Pos->Center);//位置：
//	printf("姿态：%f,%f\n",Pos_Pose->Yaw_,*yaw);

//	V_Center = pid_traj.Kp*JuLi;
	if(V_Center >= velmax)V_Center = velmax;
	else if(V_Center <= -velmax)V_Center = -velmax;
	pre_Error = JuLi;

//  if (Error[2] > linear_dist_theta) {
//        W_Center = sqrtf(2.0f * second_ord_lim_theta * (Error[2] - (linear_dist_theta*0.5 / 2.0f)));
//    } else if (Error[2] < -linear_dist_theta) {
//        W_Center = -sqrtf(2.0f * second_ord_lim_theta * (-Error[2] - (linear_dist_theta / 2.0f)));
//    } else {
//        W_Center = Error[2] * pid_traj.Kp_theta;
//    }	
		
	W_Center = 0;//pid_traj.Kp_theta*Error[2]+pid_traj.Kd_theta*(-pre_Error);
	if(W_Center >= velmax)W_Center = velmax;
	else if(W_Center <= -velmax)W_Center = -velmax;	
	pre_Error = Error[2];
	
	pid_traj.M1 = V_Center + W_Center;
	pid_traj.M2 = V_Center - W_Center;
//	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
//	pid_traj.Vl = Minos_Pilos_SiShiWuRu(&vl);
//	printf("pid_vr,pid_vl:%d,%d,%f\n",pid_traj.Vr,	pid_traj.Vl,*yaw);
}
