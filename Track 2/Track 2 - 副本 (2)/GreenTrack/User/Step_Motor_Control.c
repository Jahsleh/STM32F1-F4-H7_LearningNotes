#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"


#define CLK 168000000
#define Pre 168-1
#define MStep 16
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;
extern uint8_t Uart1_Rx_Buff[6];
extern struct Ang angle;

extern int Noise_Light_Flag;

Step_Motor Tx_Pack_RS485;
YunTai YunTai_1;
Target target_pos;
Trans_Param Odem;
PID_ pid_traj;
void NoiseLigth_Urgent_Off(void){
	HAL_GPIO_WritePin(NOISE_GPIO_Port,NOISE_Pin,1);
	HAL_GPIO_WritePin(LIGHT_GPIO_Port,LIGHT_Pin,0);
}
void NoiseLight_Urgent_Init(void){
	NoiseLigth_Urgent_Off();
}
void NoiseLight_Urgent_On(void){
	HAL_GPIO_WritePin(NOISE_GPIO_Port,NOISE_Pin,0);
	HAL_GPIO_WritePin(LIGHT_GPIO_Port,LIGHT_Pin,1);
}
double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
{
   double R = MeasureNoise_R;
   double Q = ProcessNiose_Q;
   static double x_last;
   double x_mid = x_last;
   double x_now;
   static double p_last;
   double p_mid ;
   double p_now;
   double kg;        

   x_mid=x_last; //x_last=x(k-1|k-1),x_mid=x(k|k-1)
   p_mid=p_last+Q; //p_mid=p(k|k-1),p_last=p(k-1|k-1),Q=??
   kg=p_mid/(p_mid+R); 
   x_now=x_mid+kg*(ResrcData-x_mid);
                
   p_now=(1-kg)*p_mid;//??????covariance       
   p_last = p_now; //??covariance?
   x_last = x_now; //???????
   return x_now;                
}
double KalmanFilter_y_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
{
   double R = MeasureNoise_R;
   double Q = ProcessNiose_Q;
   static double x_last;
   double x_mid = x_last;
   double x_now;
   static double p_last;
   double p_mid ;
   double p_now;
   double kg;        

   x_mid=x_last; //x_last=x(k-1|k-1),x_mid=x(k|k-1)
   p_mid=p_last+Q; //p_mid=p(k|k-1),p_last=p(k-1|k-1),Q=??
   kg=p_mid/(p_mid+R); 
   x_now=x_mid+kg*(ResrcData-x_mid);
                
   p_now=(1-kg)*p_mid;//??????covariance       
   p_last = p_now; //??covariance?
   x_last = x_now; //???????
   return x_now;                
}
int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>65000?Tr=65000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>65000?Tr=65000:Tr;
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
				Tx_Pack_RS485.Motor_Pos[0] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}		
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x02)
			{
				Tx_Pack_RS485.Motor_Pos[1] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x03)
			{
				Tx_Pack_RS485.Motor_Pos[2] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x04)
			{
				Tx_Pack_RS485.Motor_Pos[3] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x05)
			{
				Tx_Pack_RS485.Motor_Pos[4] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
			}	
			else if(Tx_Pack_RS485.Rx_Pack[0] == 0x06)
			{
				Tx_Pack_RS485.Motor_Pos[5] = (((int32_t)(((int32_t)Tx_Pack_RS485.Rx_Pack[1]<<24)|((int32_t)Tx_Pack_RS485.Rx_Pack[2]<<16)|((int32_t)Tx_Pack_RS485.Rx_Pack[3]<<8)|((int32_t)Tx_Pack_RS485.Rx_Pack[4]<<0)))*360.0f)/65535.0f;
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
		case 3:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_RESET);//dir电平控制方向
			}
			float f1 = speed*MStep*(360/1.8);
			float AutoLoad1 = CLK/f1/(Pre+1)-1;
			AutoLoad1 = Minos_Pilos_SiShiWuRu(&AutoLoad1);
			
			__HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(int)AutoLoad1/2);
			__HAL_TIM_SET_AUTORELOAD(&htim1,AutoLoad1);
			break;
		case 4:
			if(speed >0){
				speed = speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_RESET);
			}else{
				speed = -speed;
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);//dir电平控制方向
			}
			float f2 = speed*MStep*(360/1.8);
			float AutoLoad2 = CLK/f2/(Pre+1)-1;
			AutoLoad2 = Minos_Pilos_SiShiWuRu(&AutoLoad2);
			
			__HAL_TIM_SET_COMPARE(&htim8,TIM_CHANNEL_1,(int)AutoLoad2/2);
			__HAL_TIM_SET_AUTORELOAD(&htim8,AutoLoad2);		
			break;
		default:break;
/*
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
*/
		}
}

void Get_YunTai_Position(void)
{
	Get_Real_Position(3);
	Get_Real_Position(4);

	YunTai_1.Yaw = Tx_Pack_RS485.Motor_Pos[2] - YunTai_1.ZeroYaw;
	YunTai_1.Pitc = Tx_Pack_RS485.Motor_Pos[3] - YunTai_1.ZeroPitc;
}

void YunTai_Tracking_PID(Target* Pos_Pose,YunTai* Pos)
{
	float yaw_error,pitch_error;
	yaw_error = Pos_Pose->X - Pos->Yaw;
	pitch_error = Pos_Pose->Y - Pos->Pitc;
	
	yaw_error = fabs(yaw_error)<0.1?0:yaw_error;
	pitch_error = fabs(pitch_error)<0.1?0:pitch_error;
	pid_traj.M1 = -yaw_error*pid_traj.Kp_pos;
	pid_traj.M2 = pitch_error*pid_traj.Kp_pos;

}
float last_yaw_error = 0,last_pitch_error = 0;
void YunTai_Tracking_PID_Green(YunTai* Pos)
{
	float yaw_error,pitch_error;
//	yaw_error = KalmanFilter_x_acc(Pos->Error_x,6,0.2)-33;
//	pitch_error = KalmanFilter_y_acc(Pos->Error_y,6,0.2)+39;
	yaw_error = Pos->Error_x-35;
	pitch_error = Pos->Error_y+37;

	yaw_error = Pos->Error_x==0?0:yaw_error;
	pitch_error = Pos->Error_y==0?0:pitch_error;
	if(yaw_error*yaw_error+pitch_error*pitch_error < 400 && Noise_Light_Flag == 0){
			NoiseLight_Urgent_On();
	}
	else{
			NoiseLigth_Urgent_Off();
	}
	yaw_error = fabs(yaw_error)<5?0:yaw_error;
	pitch_error = fabs(pitch_error)<5?0:pitch_error;
	if(fabs(yaw_error)>=5&& fabs(yaw_error)<=15){
		pid_traj.Kp_pos = 0.0008;
	}
	else if(fabs(yaw_error)>15 && fabs(yaw_error)<25){
		pid_traj.Kp_pos = 0.0009;
	}
	else if(fabs(yaw_error)>=25){
		pid_traj.Kp_pos = 0.001;
	}
//	else{
//		pid_traj.Kp_pos = 0.00001;
//	}
	if(fabs(pitch_error)>=5 && fabs(pitch_error)<=15){
		pid_traj.Kp_theta = 0.0008;//0.0017
	}
	else if(fabs(pitch_error)>15 && fabs(pitch_error)<25){
		pid_traj.Kp_theta = 0.0009;//0.0020
	}
	else if(fabs(pitch_error)>=25){
		pid_traj.Kp_theta = 0.001;//0.0022
	}
//	else{
//		pid_traj.Kp_theta = 0.00001;
//	}
//	pid_traj.Kp_pos = fabs(yaw_error)<25?0.00090:0.00095;
//	pid_traj.Kp_theta = fabs(pitch_error)<25?0.00090:0.00095;
	pid_traj.M1 = yaw_error*pid_traj.Kp_pos; //+ pid_traj.Kd_pos*(yaw_error - last_yaw_error);
	pid_traj.M2 = pitch_error*pid_traj.Kp_theta;// + pid_traj.Kd_pos*(pitch_error -last_pitch_error);
	pid_traj.M1 = KalmanFilter_x_acc(pid_traj.M1,6,2);
	pid_traj.M2 = KalmanFilter_y_acc(pid_traj.M2,6,2);
	last_yaw_error = yaw_error;
	last_pitch_error = pitch_error;
}
//	float yaw_error,pitch_error;
//	float Distance,yaw_error_control,pitch_error_control,delt_yaw,delt_pitch;
//void YunTai_Tracking_PID_Green1(YunTai* Pos)
//{

//	yaw_error = KalmanFilter_x_acc(Pos->Error_x,6,0.2)-30;
//	pitch_error = KalmanFilter_y_acc(Pos->Error_y,6,0.2)+19;
//	yaw_error = fabs(yaw_error)<5?0:yaw_error;
//	pitch_error = fabs(pitch_error)<5?0:pitch_error;
//	if(fabs(yaw_error)>=5&& fabs(yaw_error)<=10){
//		pid_traj.Kp_pos = 0.00;
//	}
//	else if(fabs(yaw_error)>10 && fabs(yaw_error)<15){
//		pid_traj.Kp_pos = 0.0012;
//	}
//	else if(fabs(yaw_error)>=15){
//		pid_traj.Kp_pos = 0.0013;
//	}
////	else{
////		pid_traj.Kp_pos = 0.00001;
////	}
//	if(fabs(pitch_error)>=5 && fabs(pitch_error)<=10){
//		pid_traj.Kp_theta = 0.00;
//	}
//	else if(fabs(pitch_error)>10 && fabs(pitch_error)<15){
//		pid_traj.Kp_theta = 0.0012;
//	}
//	else if(fabs(pitch_error)>=15){
//		pid_traj.Kp_theta = 0.0013;
//	}
////	else{
////		pid_traj.Kp_theta = 0.00001;
////	}
//	Distance = sqrt(yaw_error*yaw_error+pitch_error*pitch_error);
//	if(Distance == 0){
//		yaw_error_control = 0;
//		pitch_error_control = 0;
//	}else{
//		delt_yaw = yaw_error/Distance;
//		delt_pitch = pitch_error/Distance;
//		for(float i = 0;i<Distance;i+=0.01){
//			yaw_error_control = i*delt_yaw;
//			pitch_error_control = i*delt_pitch;
//			pid_traj.M1 = yaw_error_control*pid_traj.Kp_pos;
//			pid_traj.M2 = pitch_error_control*pid_traj.Kp_theta;
//			ControlSpeed(3,pid_traj.M1);
//			ControlSpeed(4,pid_traj.M2);
//		}
//	}


//}

void YunTai_Enable(void){
	HAL_GPIO_WritePin(PITCH_EN_GPIO_Port,PITCH_EN_Pin,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(YAW_EN_GPIO_Port,YAW_EN_Pin,GPIO_PIN_RESET);
}
void YunTai_ReSet(void){
	YunTai_Enable();
	target_pos.X = 0.0f;
	target_pos.Y = 0.0f;
	
}
void YunTai_Disable(void){
	HAL_GPIO_WritePin(PITCH_EN_GPIO_Port,PITCH_EN_Pin,GPIO_PIN_SET);
	HAL_GPIO_WritePin(YAW_EN_GPIO_Port,YAW_EN_Pin,GPIO_PIN_SET);
}

uint8_t flag = 0;
void YunTai_Moshi1(void)
{
	if(flag == 0)
	{
		YunTai_Disable();
	}
	else if(flag == 1)
	{
		YunTai_ReSet();
	}	
}

float YunTai_yaw[7] = {0,13.5902948,-13.4859238,-13.3046465,13.67269,13.5902948,0},YunTai_pitch[7] = {0,12.486,12.3048,-13.46395,-13.420,12.486,0};
uint8_t cnt = 0;
void YunTai_Moshi2(void)
{
	YunTai_Enable();
	if(YunTai_1.Yaw < (YunTai_yaw[cnt]+0.2f) && YunTai_1.Yaw > (YunTai_yaw[cnt]-0.2f) && \
		YunTai_1.Pitc < (YunTai_pitch[cnt]+0.2f) && YunTai_1.Pitc > (YunTai_pitch[cnt]-0.2f) && cnt<7)
	{
		cnt++;
		target_pos.X = YunTai_yaw[cnt];
		target_pos.Y = YunTai_pitch[cnt];
	}
}

float YunTai_yaw1[7] = {0,13.1618,-1.84,-1.7138,13.332,13.1618,0},YunTai_pitch1[7] = {0,11.8489,12.2664,2.57,2.4335,11.8489,0};
uint8_t cnt1 = 0;
void YunTai_Moshi3(void)
{
	YunTai_Enable();
	if(YunTai_1.Yaw < (YunTai_yaw1[cnt1]+0.2f) && YunTai_1.Yaw > (YunTai_yaw1[cnt1]-0.2f) && \
		YunTai_1.Pitc < (YunTai_pitch1[cnt1]+0.2f) && YunTai_1.Pitc > (YunTai_pitch1[cnt1]-0.2f) && cnt1<7)
	{
		cnt1++;
		target_pos.X = YunTai_yaw1[cnt1];
		target_pos.Y = YunTai_pitch1[cnt1];
	}
}
float YunTai_yaw2[7] = {0},YunTai_pitch2[7] = {0},Target_Pos[2] = {0};
uint8_t cnt2 = 0;
void YunTai_Moshi4(void)
{
	YunTai_Enable();
	if(YunTai_1.Yaw < (YunTai_yaw2[cnt2]+0.2f) && YunTai_1.Yaw > (YunTai_yaw2[cnt2]-0.2f) && \
		YunTai_1.Pitc < (YunTai_pitch2[cnt2]+0.2f) && YunTai_1.Pitc > (YunTai_pitch2[cnt2]-0.2f) && cnt2<7)
	{
		cnt2++;
		target_pos.X = YunTai_yaw2[cnt2];
		target_pos.Y = YunTai_pitch2[cnt2];
	}
}
