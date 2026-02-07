#include "Robot_ARM_Control.h"
#include "math.h"
#include "Step_Motor_Com.h"
#include "stdio.h"
#include "spi.h"
#include "string.h"

ARM_Joint Robotic_Arm_Param;
uint8_t SPI_Recive[20] = {0},Buff[14];
uint8_t SPI_Rx,SPI_Cnt = 0;
float Cordinat[3] = {0,0,0};

extern Step_Motor_Pos_RX Rx_Pack_Pos;

float BaoLiu_SanWeiShu(float Num)	
{
	if(Num > 0)
	{
		Num = (int)(Num * 10.0f + 0.5f) / 10.0f;  // 保留3位小数用1000，保留4位小数用10000 加0.5是四舍五入
	}
	else if(Num < 0)
	{
		Num = (int)(Num * 10.0f - 0.5f) / 10.0f;  // 保留3位小数用1000，保留4位小数用10000 加0.5是四舍五入
	}
	return Num;
}

int Get_TargetPos_Cordinat(void)
{
	int cnt = 0,flag = 0;
	uint8_t Rx_x[4],Rx_y[4],Rx_z[4];	
	HAL_SPI_Receive(&hspi1,SPI_Recive,20,0xff);
	for(int i=0;i<20;i++)
	{
		if(SPI_Recive[i] == 0xaa)
		{
			flag = 1;
			continue;
		}
		else if(SPI_Recive[i] == 0xcc)
		{
			flag = 2;
			continue;
		}
		if(flag == 1)
		{
			Buff[cnt] = SPI_Recive[i];
			cnt++;
			if(cnt == 13 && Buff[12] == 0xbb) 
			{
				Rx_x[0] = Buff[0],Rx_x[1] = Buff[1],Rx_x[2] = Buff[2],Rx_x[3] = Buff[3];
				Rx_y[0] = Buff[4],Rx_y[1] = Buff[5],Rx_y[2] = Buff[6],Rx_y[3] = Buff[7];
				Rx_z[0] = Buff[8],Rx_z[1] = Buff[9],Rx_z[2] = Buff[10],Rx_z[3] = Buff[11];
				
				memcpy(&Cordinat[0],Rx_x,4);
				memcpy(&Cordinat[1],Rx_y,4);
				memcpy(&Cordinat[2],Rx_z,4);

				if(fabs(Cordinat[0])<0.5) Cordinat[0] = 0;
				if(fabs(Cordinat[1])<0.5) Cordinat[1] = 0;
				if(fabs(Cordinat[2])<0.5) Cordinat[2] = 0;
				
				cnt = 0;
				break;
			}
		}
		else if(flag == 2)
		{
			Buff[cnt] = SPI_Recive[i];
			cnt++;
			if(cnt == 1) 
			{
				cnt = 0;
				break;
			}			
		}			
	}
	memset(SPI_Recive,0x00,20);
	
	return 0;
}

int32_t Minos_Pilos_SiShiWuRu_Pos(float* Flo)
{
	int32_t Tr;
	
	if(*Flo >= 0)
	{
		Tr = FLOAT_TO_INT32(*Flo);
	}
	else
	{
		*Flo = fabs(*Flo);
		Tr = FLOAT_TO_INT32(*Flo);
		Tr = -Tr;
	}
	
	return Tr;
}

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

void Get_Robotic_ARM_Pos(void)
{
	Step_Motor_Resive_Real_Pos(0xe4);
	Step_Motor_Resive_Real_Pos(0xe5);
	
	Rx_Pack_Pos.Motor_Pos[4] = -(Rx_Pack_Pos.Motor_Pos[4]/65536*360);
	Rx_Pack_Pos.Motor_Pos[5] = -(Rx_Pack_Pos.Motor_Pos[5]/65536*360);//2*3.1416f
	
	Rx_Pack_Pos.Motor_Pos[4] = Minos_Pilos_SiShiWuRu_Pos(&Rx_Pack_Pos.Motor_Pos[4]);
	Rx_Pack_Pos.Motor_Pos[5] = Minos_Pilos_SiShiWuRu_Pos(&Rx_Pack_Pos.Motor_Pos[5]);
//	printf("机械臂位置：%f,%f\n",Rx_Pack_Pos.Motor_Pos[4],Rx_Pack_Pos.Motor_Pos[5]);
}

/*
先执行五号电机位置命令（初始上电位置为0°，在0-180°之间移动，绝对不能超过）
再执行四号电机位置命令（初始上电位置为0°，在0-180°之间移动，绝对不能超过）
*/
int Robot_Arm_ik(ARM_Joint* Control)
{
	static float Last_theta1 = 0,Last_theta2 = 0,Last_theta3 = 0;
	Get_Robotic_ARM_Pos();
	float theta1_1,theta3_1,theta3_2,f3_1,f3_2,f2_1,f2_2,alpha_11,alpha_12,alpha_2,theta2_1,theta2_2,theta1,theta2,theta3;
	float px = Control->Target_Pos[0],py = Control->Target_Pos[1],pz = Control->Target_Pos[2];
/*theta1 两个解*/
	theta1_1 = atan2(py, px);

/*theta3 两个解*/
	f3_1 = px*px+py*py+pz*pz-L2*L2-L3*L3;
	f3_2 = 2*L2*L3;
	theta3_1 = -pz*1/fabs(pz)*acos(f3_1/f3_2);
	theta3_2 = pz*1/fabs(pz)*acos(f3_1/f3_2);

/*theta2 两个解*/
	f2_1 = -L3*L3+L2*L2+px*px+py*py+pz*pz;
	f2_2 = 2*L2*sqrt(px*px+py*py+pz*pz);
	alpha_11 = pz*1/fabs(pz)*acos(f2_1/f2_2);
	alpha_12 = -pz*1/fabs(pz)*acos(f2_1/f2_2);
	alpha_2 = atan2(pz,sqrt(px*px+py*py));
	theta2_1 = alpha_2 + alpha_11;
	theta2_2 = alpha_2 + alpha_12;
	
	if(pz > 0)
	{
		theta1_1 = (theta1_1*Rad_2_Angle)*3.17;
		theta3_1 = ((Pi-(-theta3_1)-(Alpha3)+(theta2_1-Alpha2))*Rad_2_Angle)*3.17;
		theta2_1 = ((Alpha2-theta2_1)*Rad_2_Angle)*3.17;
	}
	else if(pz < 0)
	{
		theta1_1 = (theta1_1*Rad_2_Angle)*3.17;
		theta3_1 = ((Pi-(-theta3_2)-(Alpha3)+(theta2_2-Alpha2))*Rad_2_Angle)*3.17;
		theta2_1 = ((Alpha2-theta2_2)*Rad_2_Angle)*3.17;
	}
	else 
	{
		return -1;
	}
	theta1 = theta1_1;//- Last_theta1;
	theta2 = theta2_1 - Rx_Pack_Pos.Motor_Pos[4];//- Last_theta2
	theta3 = theta3_1 - Rx_Pack_Pos.Motor_Pos[5];//- Last_theta3

	Last_theta1 = theta1_1;
	Last_theta2 = theta2_1;
	Last_theta3 = theta3_1;
	
	theta1 = Minos_Pilos_SiShiWuRu(&theta1);
	theta2 = Minos_Pilos_SiShiWuRu(&theta2);
	theta3 = Minos_Pilos_SiShiWuRu(&theta3);
	
//	theta1 = Minos_Pilos_SiShiWuRu_Pos(&theta1);
//	theta2 = Minos_Pilos_SiShiWuRu_Pos(&theta2);
//	theta3 = Minos_Pilos_SiShiWuRu_Pos(&theta3);	
	
	Control->J_Motor[0] = theta1;
	Control->J_Motor[1] = theta2; 
	Control->J_Motor[2] = theta3;

	Step_Motor_Speed_Control(0xe4,Control->J_Motor[1]);
	Step_Motor_Speed_Control(0xe5,Control->J_Motor[2]);	
//	printf("机械臂输入：%d,%d,%d\n",Control->J_Motor[0],Control->J_Motor[1],Control->J_Motor[2]);
	
//	Step_Motor_Pos_Control(0xe4,20,Control->J_Motor[1]);
//	Step_Motor_Pos_Control(0xe5,20,Control->J_Motor[2]);

	return 0;
}
