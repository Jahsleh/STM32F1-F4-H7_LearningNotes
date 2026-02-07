#include "Step_Motor_Control.h"
#include "math.h"
#include "usart.h"
#include "string.h"
#include "stdio.h"
#include "tjc_usart_hmi.h"

#define CLK 168000000
#define Pre 168-1
#define MStep 16
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;
extern uint8_t Uart1_Rx_Buff[6];
extern struct Ang angle;
extern uint8_t Cmd1;
float YunTai_yaw2[7] = {0},YunTai_pitch2[7] = {0},Target_Pos[2] = {0},HongPoint[2] = {0,0};
uint8_t cnt2 = 0;
extern uint8_t finsh;

extern uint8_t Uart1_Rx_Buff[6],Uart3_Rx_Buff[18];

Step_Motor Tx_Pack_RS485;
YunTai YunTai_1;
Target target_pos;
Trans_Param Odem;
PID_ pid_traj;
Point ChaBu_Start,ChaBu_End;

int32_t Minos_Pilos_SiShiWuRu(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>50000?Tr=50000:Tr;
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = Tr>50000?Tr=50000:Tr;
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

void YunTai_Tracking_PID_MoShi4(Target* Pos_Pose,YunTai* Pos)
{
	float yaw_error,pitch_error;
	yaw_error = Pos_Pose->X - HongPoint[0];
	pitch_error = Pos_Pose->Y - HongPoint[1];
	
//	yaw_error = fabs(yaw_error)<3?0:yaw_error;
//	pitch_error = fabs(pitch_error)<3?0:pitch_error;
	pid_traj.M1 = yaw_error*pid_traj.Kp_pos;
	pid_traj.M2 = -pitch_error*pid_traj.Kp_pos;
}

// 直线插补函数
void linearInterpolation(Point start, Point end) {
    double dx = end.x - start.x;
    double dy = end.y - start.y;
    double distance = sqrt(dx * dx + dy * dy);
    
    // 计算单位向量
    double unitX = dx / distance;
    double unitY = dy / distance;

    // 逐步插补并输出结果
    for (double i = 0; i <= distance; i += 0.02) {
        Point interpolatedPoint;
        interpolatedPoint.x = start.x + i * unitX;
        interpolatedPoint.y = start.y + i * unitY;
				target_pos.X = interpolatedPoint.x;
				target_pos.Y = interpolatedPoint.y;
				Get_YunTai_Position();
				YunTai_Tracking_PID(&target_pos,&YunTai_1);
				ControlSpeed(3,pid_traj.M1);		
				ControlSpeed(4,pid_traj.M2);	
				Cmd1 = Packet_Parsing();			
				if(Cmd1 == 0x11){
					cnt2 = -1;
					uint8_t temp1[3] = {0x0a,0x03,0x0b};
					HAL_UART_Transmit(&huart3,temp1,3,0xffff);	

					break;
				}							
    }
}
void linearInterpolation2(Point start, Point end) {
    double dx = end.x - start.x;
    double dy = end.y - start.y;
    double distance = sqrt(dx * dx + dy * dy);
    
    // 计算单位向量
    double unitX = dx / distance;
    double unitY = dy / distance;

    // 逐步插补并输出结果
    for (double i = 0; i <= distance; i += 0.3) {

        Point interpolatedPoint;
        interpolatedPoint.x = start.x + i * unitX;
        interpolatedPoint.y = start.y + i * unitY;
				target_pos.X = interpolatedPoint.x;
				target_pos.Y = interpolatedPoint.y;
				Get_YunTai_Position();
				YunTai_Tracking_PID_MoShi4(&target_pos,&YunTai_1);
				ControlSpeed(3,pid_traj.M1);		
				ControlSpeed(4,pid_traj.M2);
				Cmd1 = Packet_Parsing();	
				if(Cmd1 == 0x11){
					cnt2 = -1;
					uint8_t temp1[3] = {0x0a,0x03,0x0b};
					HAL_UART_Transmit(&huart3,temp1,3,0xffff);	

					break;
				}
    }
}
void YunTai_Enable(void){
	HAL_GPIO_WritePin(PITCH_EN_GPIO_Port,PITCH_EN_Pin,GPIO_PIN_RESET);
	HAL_GPIO_WritePin(YAW_EN_GPIO_Port,YAW_EN_Pin,GPIO_PIN_RESET);
}
void YunTai_ReSet(void){
	pid_traj.Kp_pos = 0.008;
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

//float YunTai_yaw[7] = {0,13.5902948,-13.4859238,-13.3046465,13.67269,13.5902948,0},YunTai_pitch[7] = {0,12.486,12.3048,-13.46395,-13.420,12.486,0};
uint8_t cnt = 0;
float YunTai_yaw[7] = {0,13.5002948,-13.4859238,-13.5046465,13.57269,13.5902948,0},YunTai_pitch[7] = {0,12.186,12.3048,-13.46395,-13.420,12.486,0};

void YunTai_Moshi2(void)
{
	YunTai_Enable();
	pid_traj.Kp_pos = 0.003;
	Get_YunTai_Position();
	if(YunTai_1.Yaw < (YunTai_yaw[cnt]+0.1f) && YunTai_1.Yaw > (YunTai_yaw[cnt]-0.1f) && \
		YunTai_1.Pitc < (YunTai_pitch[cnt]+0.1f) && YunTai_1.Pitc > (YunTai_pitch[cnt]-0.1) && cnt<7)
	{
		cnt++;
		target_pos.X = YunTai_yaw[cnt];
		target_pos.Y = YunTai_pitch[cnt];
//			ChaBu_Start.x = YunTai_yaw[cnt];
//			ChaBu_Start.y = YunTai_pitch[cnt];
//			ChaBu_End.x = YunTai_yaw[cnt+1];
//			ChaBu_End.y = YunTai_pitch[cnt+1];
//			linearInterpolation2(ChaBu_Start,ChaBu_End);
//			cnt++;
//		ControlSpeed(3,0);		
//		ControlSpeed(4,0);
//		HAL_Delay(100);
		if(cnt == 7)cnt = 7;
	}
}

float YunTai_yaw1[7] = {0,13.0518,-1.84,-1.84,13.0518,13.0518,0},YunTai_pitch1[7] = {0,12.0664,12.3664,2.57,2.57,12.0664,0};
//float YunTai_yaw1[13] = {0,6.5259,13.0518,5.6059,-1.84,-1.84,-1.84,5.6059,13.0518,13.0518,13.0518,6.5259,0},YunTai_pitch1[13] = {0,6.0332,12.0664,12.2164,12.3664,7.46835,2.57,2.57,2.57,7.46835,12.0664,6.0332,0};
uint8_t cnt1 = 0;
void YunTai_Moshi3(void)
{
	YunTai_Enable();
	pid_traj.Kp_pos = 0.002;
	Get_YunTai_Position();
	if(YunTai_1.Yaw < (YunTai_yaw1[cnt1]+0.3f) && YunTai_1.Yaw > (YunTai_yaw1[cnt1]-0.3f) && \
		YunTai_1.Pitc < (YunTai_pitch1[cnt1]+0.3f) && YunTai_1.Pitc > (YunTai_pitch1[cnt1]-0.3f) && cnt1<6)
	{
//		cnt1++;
//		target_pos.X = YunTai_yaw1[cnt1];
//		target_pos.Y = YunTai_pitch1[cnt1];
//		ControlSpeed(3,0);		
//		ControlSpeed(4,0)			
			ChaBu_Start.x = YunTai_yaw1[cnt1];
			ChaBu_Start.y = YunTai_pitch1[cnt1];
			ChaBu_End.x = YunTai_yaw1[cnt1+1];
			ChaBu_End.y = YunTai_pitch1[cnt1+1];
			linearInterpolation(ChaBu_Start,ChaBu_End);
			cnt1++;
			ControlSpeed(3,0);		
			ControlSpeed(4,0);
	}
	if(cnt1 == 6){
		cnt1 = 0;
	}
}

void YunTai_Moshi4(void)
{
	YunTai_Enable();
	pid_traj.Kp_pos = 0.00003;
	if(finsh == 1){
	if(HongPoint[0] < (YunTai_yaw2[cnt2]+5.0f) && HongPoint[0] > (YunTai_yaw2[cnt2]-5.0f) && \
		HongPoint[1] < (YunTai_pitch2[cnt2]+5.0f) && HongPoint[1] > (YunTai_pitch2[cnt2]-5.0f) && cnt2<7)
	{
		cnt2++;		
		target_pos.X = YunTai_yaw2[cnt2];
		target_pos.Y = YunTai_pitch2[cnt2];
//	
//			ChaBu_Start.x = YunTai_yaw2[cnt2];
//			ChaBu_Start.y = YunTai_pitch2[cnt2];
//			ChaBu_End.x = YunTai_yaw2[cnt2+1];
//			ChaBu_End.y = YunTai_pitch2[cnt2+1];
//			linearInterpolation2(ChaBu_Start,ChaBu_End);

//			HAL_Delay(100);

			if(cnt2 == 7)
			{

				cnt2 = 0;
			}
	}
	finsh = 0;
	}
}
