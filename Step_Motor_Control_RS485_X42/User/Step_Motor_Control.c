#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"

Step_Motor Tx_Pack_RS485;

Fk_ Chassis_Speed;
Fk_ Chassis_Odem;
Trans_Param Odem;
PID_ pid_traj;

extern struct User_USART JY901_data;
extern uint8_t Uart1_Rx_Buff[8];


int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>4000?Tr=4000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>4000?Tr=4000:Tr;
		Tr = -Tr;
	}
	
	return Tr;
}

int Instruction_Excution_Test(uint8_t motor_id)
{
	while(1)
	{
		HAL_Delay(1);
		if(Tx_Pack_RS485.Motor_State == 0x01 && motor_id == Tx_Pack_RS485.Motor_ID)
		{
			Tx_Pack_RS485.Motor_ID = 0;
			Tx_Pack_RS485.Motor_State = 0;			
			return HAL_OK;
		}
	}
}

int Instruction_Excution_Test_Speed(uint8_t motor_id)
{
	while(1)
	{
		HAL_Delay(1);
		if(Tx_Pack_RS485.Motor_State == 0x02 && motor_id == Tx_Pack_RS485.Motor_ID)
		{
			Tx_Pack_RS485.Motor_ID = 0;
			Tx_Pack_RS485.Motor_State = 0;			
			return HAL_OK;
		}
	}
}

void Get_Pos_Instruction_Excution(void)
{
	if(Uart1_Rx_Buff[1] == 0x35 && Uart1_Rx_Buff[5] == 0x6B)
	{
		float Rx_Speed = (float)((Uart1_Rx_Buff[3]<<8)+Uart1_Rx_Buff[4]);
		Rx_Speed = Rx_Speed*0.1f;
		Rx_Speed = Uart1_Rx_Buff[2]==0?Rx_Speed:-Rx_Speed;
		if(Uart1_Rx_Buff[0] == 0x01)
		{
			Tx_Pack_RS485.Motor_Speed[0] = Rx_Speed;
		}
		else if(Uart1_Rx_Buff[0] == 0x02)
		{
			Tx_Pack_RS485.Motor_Speed[1] = Rx_Speed;
		}
		Tx_Pack_RS485.Motor_ID = Uart1_Rx_Buff[0];
		Tx_Pack_RS485.Motor_State = 0x02;
		memset(Uart1_Rx_Buff,0x00,8); //清空数组		
	}	
	else if(Uart1_Rx_Buff[1] == 0x36 && Uart1_Rx_Buff[7] == 0x6B)
	{
		float Pos = (uint32_t)(
											((uint32_t)Uart1_Rx_Buff[3] << 24)		|
											((uint32_t)Uart1_Rx_Buff[4] << 16)  	|
											((uint32_t)Uart1_Rx_Buff[5] << 8)   	|
											((uint32_t)Uart1_Rx_Buff[6] << 0)
													);
		Pos = Pos*0.1f;
		Pos = Uart1_Rx_Buff[2]==0?Pos:-Pos;
		if(Uart1_Rx_Buff[0] == 0x01)
		{
			Tx_Pack_RS485.Motor_Pos[0] = Pos;
		}		
		else if(Uart1_Rx_Buff[0] == 0x02)
		{
			Tx_Pack_RS485.Motor_Pos[1] = Pos;
		}		
		else if(Uart1_Rx_Buff[0] == 0x03)
		{
			Tx_Pack_RS485.Motor_Pos[2] = Pos;
		}		
		else if(Uart1_Rx_Buff[0] == 0x04)
		{
			Tx_Pack_RS485.Motor_Pos[3] = Pos;
		}
		Tx_Pack_RS485.Motor_ID = Uart1_Rx_Buff[0];
		Tx_Pack_RS485.Motor_State = 0x01;
		memset(Uart1_Rx_Buff,0x00,8); //清空数组		
	}
}

int Speed_Control(uint8_t ID,int16_t Speed,uint16_t ACC)
{
	uint8_t Pack_[9];
	Speed *= 10;
	
	if(Speed >= 0)
	{
		Speed = Speed;
		Pack_[2] = 0;
	}
	else if(Speed < 0)
	{
		Speed = -Speed;
		Pack_[2] = 1;
	}
	
	Pack_[0] = ID;
	Pack_[1] = 0xF6;
	Pack_[3] = (uint8_t)(ACC>>8);
	Pack_[4] = (uint8_t)ACC;
	Pack_[5] = (int8_t)(Speed>>8);
	Pack_[6] = (uint8_t)Speed;
	Pack_[7] = 1;
	Pack_[8] = 0x6B;

	HAL_UART_Transmit(&huart1,Pack_,9,3);
	HAL_Delay(1);
	
	return HAL_OK;
}

void Set_TongBu(void)
{
	uint8_t Pack_[4] = {0x00,0xFF,0x66,0x6B};
	
	HAL_UART_Transmit(&huart1,Pack_,4,1);
	HAL_Delay(1);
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
	if(uart_choos == 2) HAL_UART_Transmit(&huart1,Pack_,9,1);	
	return HAL_OK;
}

int Get_Real_Position(uint8_t ID)
{
	uint8_t Pack_[3];
	
	Pack_[0] = ID;
	Pack_[1] = 0x36;
	Pack_[2] = 0x6B;
	
	HAL_UART_Transmit(&huart1,Pack_,3,1);		
	Instruction_Excution_Test(ID);
	
	return HAL_OK;	
}

int Get_Real_Speed(uint8_t ID)
{
	uint8_t Pack_[3];
	
	Pack_[0] = ID;
	Pack_[1] = 0x35;
	Pack_[2] = 0x6B;
	
	HAL_UART_Transmit(&huart1,Pack_,3,1);	
	Instruction_Excution_Test_Speed(ID);	

	return HAL_OK;	
}

void Get_Chassis_FK_Odem(void)
{
	Get_Real_Position(1);
	Get_Real_Position(2);
//	printf("步进电机位置%f,%f\n",Tx_Pack_RS485.Motor_Pos[0],Tx_Pack_RS485.Motor_Pos[1]);	
	
	/*正运动学解算里程计*/			
	Chassis_Odem.Omega_ = (R_Wheel/L)*((Tx_Pack_RS485.Motor_Pos[0]+Tx_Pack_RS485.Motor_Pos[1]));//角度deg
	Chassis_Odem.Center = (R_Wheel/2)*((-Tx_Pack_RS485.Motor_Pos[0]+Tx_Pack_RS485.Motor_Pos[1])*Angle_2_Rad);
	/*
	if(fabs(Chassis_Odem.Center )< 0.001)Chassis_Odem.Center = 0;		
	if(fabs(Chassis_Odem.Omega_ )< 0.001)Chassis_Odem.Omega_ = 0;	
	
	Chassis_Odem.Center = KalmanFilter_Chassis_Speed_Vy(Chassis_Odem.Center,0.1,1);
	Chassis_Odem.Omega_ = KalmanFilter_Chassis_Speed_W(Chassis_Odem.Omega_,0.1,1);
	*/
	//	printf("正运动学解算位姿：%f,%f\n",Chassis_Odem.Center,Chassis_Odem.Omega_);	
}
float pos = 0,theta_ = 0;
void Get_Chassis_FK_Odem_Speed(void)
{
	Get_Real_Speed(1);
	Get_Real_Speed(2);
//	printf("步进电机速度%f,%f\n",Tx_Pack_RS485.Motor_Speed[0],Tx_Pack_RS485.Motor_Speed[1]);	//RPM
	
	/*正运动学解算里程计*/			
	Chassis_Speed.Omega_ = (R_Wheel/L)*((Tx_Pack_RS485.Motor_Speed[0]+Tx_Pack_RS485.Motor_Speed[1]))/60.0f;//角度deg
	Chassis_Speed.Center = (R_Wheel/2)*((-Tx_Pack_RS485.Motor_Speed[0]+Tx_Pack_RS485.Motor_Speed[1])/60.0f)*2*Pi;
	
	pos = pos + Chassis_Speed.Center*0.03f;
	theta_ = theta_ + Chassis_Speed.Omega_*0.03f;
//	Chassis_Odem.Center = pos;
//	Chassis_Odem.Omega_ = theta_;	
	/*
	if(fabs(Chassis_Speed.Center )< 0.001)Chassis_Speed.Center = 0;		
	if(fabs(Chassis_Speed.Omega_ )< 0.001)Chassis_Speed.Omega_ = 0;	
	
	Chassis_Speed.Center = KalmanFilter_Chassis_Speed_Vy(Chassis_Odem.Center,0.1,1);
	Chassis_Speed.Omega_ = KalmanFilter_Chassis_Speed_W(Chassis_Odem.Omega_,0.1,1);
	*/
	//	printf("正运动学解算速度：%f,%f\n",Chassis_Speed.Center,Chassis_Speed.Omega_);	
}

float vr,vl,V_Center,W_Center,Pos_Error = 0,Yaw_Error = 0;
void Trajectory_Tracking_PID(Target* Pos_Pose,Fk_* Pos,float* yaw)
{
	Pos_Error = Pos_Pose->S - Pos->Center;
	Pos_Error = fabs(Pos_Error)<0.003?0:Pos_Error;	
	
	Yaw_Error = Pos_Pose->Yaw_ - Pos->Omega_;
//	if(Yaw_Error > 180)Pos_Pose->Yaw_ = Yaw_Error - 360;
//	else if(Yaw_Error < -180)Pos_Pose->Yaw_ = Yaw_Error + 360;		
	Yaw_Error = fabs(Yaw_Error)<0.3?0:Yaw_Error;

//	printf("%f,%f\n",Pos_Pose->S,Pos->Center);//位置：
//	printf("姿态：%f,%f\n",Pos_Pose->Yaw_,*yaw);

	V_Center = pid_traj.Kp_pos*Pos_Error;
	W_Center = pid_traj.Kp_yaw*Yaw_Error;
	
	vr = V_Center + W_Center;
	vl = V_Center - W_Center;
	
	pid_traj.Vr = Minos_Pilos_SiShiWuRu(&vr);
	pid_traj.Vl = -Minos_Pilos_SiShiWuRu(&vl);
}
