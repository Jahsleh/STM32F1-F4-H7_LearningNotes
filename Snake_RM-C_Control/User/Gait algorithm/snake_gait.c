#include"snake_gait.h"
#include"math.h"
#include"stdint.h"
#include"math.h"

typedef struct
{
	float Real_Angle[5];
	float Joint_M1,Joint_M2;
}
Sanke_DataTypedef;

Sanke_DataTypedef Roll;
static Sanke_DataTypedef Peristalsis;

/*
*本来是铜鼓怕各种传感器的信息来计算步态和高度的，后来取消了
*/
float Snake_Roll_Angle(float height)
{ 
	float Theory_angle;
	
	return Theory_angle;           //返回理论角度
}

/*
*左滚步态
*/
void Snake_Roll_Left_1(float theory_angle)
{
	static int flag = 0;
	if(flag ==0) 
	{
		Roll.Real_Angle[0] = theory_angle;
		flag = 1;
	}
	else if(flag ==1)
	{
		Roll.Real_Angle[0] = -theory_angle;	
		flag = 0;		
	}
	for(int cnt_id = 16;cnt_id > 0;cnt_id--)
	{
		FSUS_SetServoAngle(servoUsart,cnt_id,Roll.Real_Angle[0],interval,power,wait);	
		HAL_Delay(100);		
		FSUS_SetServoAngle(servoUsart,cnt_id+1,Roll.Real_Angle[0],interval,power,wait);	
		HAL_Delay(100);					
	}	
}

/*
*右滚步态
*/
void Snake_Roll_Right_1(float theory_angle)
{
	static int flag = 0;
	if(flag ==0) 
	{
		Roll.Real_Angle[0] = theory_angle;
		flag = 1;
	}
	else if(flag ==1)
	{
		Roll.Real_Angle[0] = -theory_angle;	
		flag = 0;		
	}
	for(int cnt_id =1;cnt_id <= 16;cnt_id++)
	{
		FSUS_SetServoAngle(servoUsart,cnt_id,Roll.Real_Angle[0],interval,power,wait);	
		HAL_Delay(100);		
		FSUS_SetServoAngle(servoUsart,cnt_id+1,Roll.Real_Angle[0],interval,power,wait);	
		HAL_Delay(100);					
	}	
}

static int flag = 0,cnt = 0;
void Snake_Roll_Right_2(float theory_angle)
{
	Roll.Real_Angle[0] = theory_angle;
	Roll.Real_Angle[1] = -theory_angle;	
	while(1)
	{
	cnt++;

	if(cnt == 2) 
	{
		Roll.Real_Angle[0] = -Roll.Real_Angle[0];
		Roll.Real_Angle[1] = -Roll.Real_Angle[1];
		cnt = 0;
	}
//	if(flag == 1)
//	{
//		for(int cnt_id = 2;cnt_id <= 14;cnt_id += 2)
//		{
			FSUS_SetServoAngle(servoUsart,2,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,4,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,6,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,8,Roll.Real_Angle[1],interval,power,wait);	
			FSUS_SetServoAngle(servoUsart,10,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,12,Roll.Real_Angle[1],interval,power,wait);	
			FSUS_SetServoAngle(servoUsart,14,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,16,Roll.Real_Angle[1],interval,power,wait);			
//		}	
//		flag = 0;
//  }
//	if(flag == 0)
//	{
//		for(int cnt_id = 1;cnt_id <= 13;cnt_id += 2)
//		{
		HAL_Delay(100);
			FSUS_SetServoAngle(servoUsart,1,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,3,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,5,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,7,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,9,Roll.Real_Angle[1],interval,power,wait);		
			FSUS_SetServoAngle(servoUsart,11,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,13,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,15,Roll.Real_Angle[0],interval,power,wait);		
//		}
//		flag = 1;
//  }	
	HAL_Delay(100);
}
}

void Snake_Roll_Left_2(float theory_angle)
{
	Roll.Real_Angle[0] = theory_angle;
	Roll.Real_Angle[1] = -theory_angle;	
	while(1)
	{
	cnt++;

	if(cnt == 2) 
	{
		Roll.Real_Angle[0] = -Roll.Real_Angle[0];
		Roll.Real_Angle[1] = -Roll.Real_Angle[1];
		cnt = 0;
	}
//	if(flag == 1)
//	{
//		for(int cnt_id = 2;cnt_id <= 14;cnt_id += 2)
//		{
			FSUS_SetServoAngle(servoUsart,2,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,4,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,6,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,8,Roll.Real_Angle[0],interval,power,wait);	
			FSUS_SetServoAngle(servoUsart,10,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,12,Roll.Real_Angle[0],interval,power,wait);	
			FSUS_SetServoAngle(servoUsart,14,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,16,Roll.Real_Angle[0],interval,power,wait);			
//		}	
//		flag = 0;
//  }
//	if(flag == 0)
//	{
//		for(int cnt_id = 1;cnt_id <= 13;cnt_id += 2)
//		{
		HAL_Delay(100);
			FSUS_SetServoAngle(servoUsart,1,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,3,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,5,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,7,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,9,Roll.Real_Angle[0],interval,power,wait);		
			FSUS_SetServoAngle(servoUsart,11,Roll.Real_Angle[1],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,13,Roll.Real_Angle[0],interval,power,wait);
			FSUS_SetServoAngle(servoUsart,15,Roll.Real_Angle[1],interval,power,wait);		
//		}
//		flag = 1;
//  }	
	  HAL_Delay(100);
}
}

/*
*四节蛇形步态
*主要前进为主，还可能用在两个物体中间向上爬行
*/
void Snake_Peristalsis(float Step)
{
	int cnt_id = 1;
	Peristalsis.Real_Angle[0] = acos(((Step - Joint_L)/2)/Joint_L)*RADIAN;
  Peristalsis.Real_Angle[1]	= -Peristalsis.Real_Angle[0];
  Peristalsis.Real_Angle[2] = 2*Peristalsis.Real_Angle[0];	
	
	FSUS_SetServoAngle(servoUsart,SERVO2,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO4,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO6,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO8,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO10,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO12,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO14,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO16,0,interval,power,wait);			
	HAL_Delay(120);
	for(cnt_id = 1;cnt_id <= 9;cnt_id += 2)
	{	
		if(cnt_id == 3 || cnt_id == 7)
		{
			Peristalsis.Real_Angle[0]	= -Peristalsis.Real_Angle[0];	
			Peristalsis.Real_Angle[1]	= -Peristalsis.Real_Angle[1];
			Peristalsis.Real_Angle[2] = -Peristalsis.Real_Angle[2];
		}
		else if(cnt_id == 5 || cnt_id == 9)
		{
			Peristalsis.Real_Angle[0]	= -Peristalsis.Real_Angle[0];	
			Peristalsis.Real_Angle[1]	= -Peristalsis.Real_Angle[1];	
			Peristalsis.Real_Angle[2] = -Peristalsis.Real_Angle[2];
		}
		FSUS_SetServoAngle(servoUsart,cnt_id-2,0,interval,power,wait);				
		FSUS_SetServoAngle(servoUsart,cnt_id,Peristalsis.Real_Angle[0],interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,cnt_id+2,Peristalsis.Real_Angle[2],interval,power,wait);
		FSUS_SetServoAngle(servoUsart,cnt_id+4,Peristalsis.Real_Angle[0],interval,power,wait);  
		HAL_Delay(120);
		FSUS_SetServoAngle(servoUsart,cnt_id,Peristalsis.Real_Angle[0],interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,cnt_id+2,Peristalsis.Real_Angle[0],interval,power,wait);
		FSUS_SetServoAngle(servoUsart,cnt_id+4,Peristalsis.Real_Angle[1],interval,power,wait);  
		FSUS_SetServoAngle(servoUsart,cnt_id+6,Peristalsis.Real_Angle[1],interval,power,wait);	
		HAL_Delay(120);
	}	
	FSUS_SetServoAngle(servoUsart,cnt_id-2,0,interval,power,wait);			
	FSUS_SetServoAngle(servoUsart,cnt_id,Peristalsis.Real_Angle[1],interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,cnt_id+2,-Peristalsis.Real_Angle[2],interval,power,wait);
	FSUS_SetServoAngle(servoUsart,cnt_id+4,Peristalsis.Real_Angle[1],interval,power,wait); 	
	HAL_Delay(120);
	FSUS_SetServoAngle(servoUsart,cnt_id,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,cnt_id+2,0,interval,power,wait);
	FSUS_SetServoAngle(servoUsart,cnt_id+4,0,interval,power,wait);  
	HAL_Delay(120);	
}

/*
*五节蛇形步态
*前进步态稳定，可能用在侧面的移动
*/
void Snake_Front(float Step)
{
	int cnt = 1;
	Peristalsis.Joint_M2 = 0.3 * Step;
	Peristalsis.Joint_M1 = 0.6667 * Peristalsis.Joint_M2;
	
	Peristalsis.Real_Angle[0] = acos(Peristalsis.Joint_M1/Joint_L)*RADIAN;
	Peristalsis.Real_Angle[1] = Peristalsis.Real_Angle[0] - acos(Peristalsis.Joint_M2/Joint_L)*RADIAN;
	Peristalsis.Real_Angle[2] = 2 * acos(Peristalsis.Joint_M2/Joint_L)*RADIAN;
	Peristalsis.Real_Angle[3] = (90-Peristalsis.Real_Angle[2]/2) - asin(Peristalsis.Joint_M1/Joint_L)*RADIAN;
	Peristalsis.Real_Angle[4] = Peristalsis.Real_Angle[0];
	
	FSUS_SetServoAngle(servoUsart,SERVO2,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO4,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO6,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO8,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO10,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO12,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,SERVO14,0,interval,power,wait);		
	FSUS_SetServoAngle(servoUsart,SERVO16,0,interval,power,wait);			
	HAL_Delay(100);	
	
	for(cnt = 1;cnt <= 7;cnt += 2)
	{
		FSUS_SetServoAngle(servoUsart,cnt-2,0,interval,power,wait);			
		FSUS_SetServoAngle(servoUsart,cnt,Peristalsis.Real_Angle[0],interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,cnt+2,Peristalsis.Real_Angle[1],interval,power,wait);
		FSUS_SetServoAngle(servoUsart,cnt+4,Peristalsis.Real_Angle[2],interval,power,wait);
		FSUS_SetServoAngle(servoUsart,cnt+6,Peristalsis.Real_Angle[3],interval,power,wait);
		FSUS_SetServoAngle(servoUsart,cnt+8,Peristalsis.Real_Angle[4],interval,power,wait);
		HAL_Delay(1000);		
		if(cnt == 3 || cnt == 7)
		{
			Peristalsis.Real_Angle[0] = Peristalsis.Real_Angle[0];
			Peristalsis.Real_Angle[1] = Peristalsis.Real_Angle[1];
			Peristalsis.Real_Angle[2] = -Peristalsis.Real_Angle[2];
			Peristalsis.Real_Angle[3] = Peristalsis.Real_Angle[3];
			Peristalsis.Real_Angle[4] = Peristalsis.Real_Angle[4];				
		}
		else
		{
			Peristalsis.Real_Angle[0] = -Peristalsis.Real_Angle[0];
			Peristalsis.Real_Angle[1] = -Peristalsis.Real_Angle[1];
			Peristalsis.Real_Angle[2] = Peristalsis.Real_Angle[2];
			Peristalsis.Real_Angle[3] = -Peristalsis.Real_Angle[3];
			Peristalsis.Real_Angle[4] = -Peristalsis.Real_Angle[4];					
		}
	}
	FSUS_SetServoAngle(servoUsart,cnt,0,interval,power,wait);	
	FSUS_SetServoAngle(servoUsart,cnt+2,0,interval,power,wait);
	FSUS_SetServoAngle(servoUsart,cnt+4,0,interval,power,wait);
	FSUS_SetServoAngle(servoUsart,cnt+6,0,interval,power,wait);
	FSUS_SetServoAngle(servoUsart,cnt+8,0,interval,power,wait);		
	HAL_Delay(1000);
}

float theta = 0;
int m = 1,n = 1,angle = 0;
float t = 0;
void Snake_Front_Mine1(void)  //三维前进
{
	t += 0.05;
	float A1 = -0.8,omiga1 = 5,k1 = -2,gama1 = 0.3;
	for(cnt = m;cnt <= 16;cnt += n)
	{
    theta = A1*sin(omiga1*t+k1*cnt)+gama1;
		angle = theta*RADIAN;
		FSUS_SetServoAngle(servoUsart,cnt,angle,interval,power,wait);		
		HAL_Delay(5);
	}
}
void Snake_Front_Mine8(void)  //三维后退
{
	t += 0.05;
	float A1 = 0.8,omiga1 = 5,k1 = 2,gama1 = -0.3; //-0.3
	for(cnt = m;cnt <= 16;cnt += n)
	{
    theta = A1*sin(omiga1*t+k1*cnt)+gama1;
		angle = theta*RADIAN;
		FSUS_SetServoAngle(servoUsart,cnt,angle,interval,power,wait);		
		HAL_Delay(5);
	}
}

void Snake_Front_Mine7(void)  //管道螺旋
{
	t += 0.05;
	float A7 = 1.1,omiga7 = 3.14,k7 = 1.3,gama7 = 0;
	for(cnt = m;cnt <= 16;cnt += n)
	{
    theta = A7*sin(omiga7*t+k7*cnt)+gama7;
		angle = theta*RADIAN;
		FSUS_SetServoAngle(servoUsart,cnt,angle,interval,power,wait);		
		HAL_Delay(5);
	}
}
void Snake_Front_Mine10(void)  //原地转圈向左（三维蠕动）
{
	t += 0.05;
	float A = -0.6,omiga = 5;
  for (cnt = 1;cnt <= 8;cnt++)
	{
    theta = A*sin(omiga*t+(-2)*cnt);
//		float theta1 = -A*sin(omiga*t+(2)*cnt);
    FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
//		FSUS_SetServoAngle(servoUsart,cnt+8,theta1*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
	A = 0.6,omiga = 5;
	for (cnt = 9;cnt <= 16;cnt++)
	{
    theta = A*sin(omiga*t+(2)*cnt);
    FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
}
void Snake_Front_Mine11(void)  //原地转圈向右
{
	t += 0.05;
	float A = 0.6,omiga = 5;
  for (cnt = 1;cnt <= 8;cnt++)
	{
    theta = A*sin(omiga*t+(2)*cnt);
//		float theta1 = -A*sin(omiga*t+(2)*cnt);
    FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
//		FSUS_SetServoAngle(servoUsart,cnt+8,theta1*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
	A = -0.6,omiga = 5;
	for (cnt = 9;cnt <= 16;cnt++)
	{
    theta = A*sin(omiga*t+(-2)*cnt);
    FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
}

int m1 = 2,n1 = 2;
void Snake_Front_Mine6(void)
{
		FSUS_SetServoAngle(servoUsart,SERVO1,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO3,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO5,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO7,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO9,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO11,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO13,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO15,0,interval,power,wait);		
	t += 0.05;
	float A = -1,omiga = 5,k = 1,gama = 0;
	for(cnt = m1;cnt <= 16;cnt += n1)
	{
    theta = A*sin(omiga*t+k*cnt)+gama;
		angle = theta*RADIAN;
		FSUS_SetServoAngle(servoUsart,cnt,angle,interval,power,wait);		
		HAL_Delay(5);
	}
}

/*滚动算法1，比另一个运算量和运行周期大了一点*/
void Snake_Front_Mine2(void)
{
	t += 0.05;
	float A_V2 = 20*(3.14/180);
	int speed = 7;
  for(int i=1,j=2;i<=15,j<=16;i+=2,j+=2)
	{
		cnt++;
		float p_sin = A_V2*sin(t*speed)*RADIAN;
		float p_cos = A_V2*cos(t*speed)*RADIAN;
		if(cnt%2==0)p_sin = -p_sin,p_cos = -p_cos;
		FSUS_SetServoAngle(servoUsart,i,p_sin,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,j,p_cos,interval,power,wait);	
		HAL_Delay(5);
	}
}

/*滚动算法2，比上面的简单，运行周期短*/
void Snake_Front_Mine3(void)
{
	t += 0.05;
	float A = 0.4,omiga = -7;
  for (cnt = 1;cnt <= 16;cnt++)
	{
     theta = A*sin(omiga*t+(3.14/2)*cnt);
		if(cnt > 8) theta = -theta;
     FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
}
void Snake_Front_Mine9(void)
{
	t += 0.05;
	float A = 0.4,omiga = 7;
  for (cnt = 1;cnt <= 16;cnt++)
	{
     theta = A*sin(omiga*t+(3.14/2)*cnt);
     FSUS_SetServoAngle(servoUsart,cnt,theta*RADIAN,interval,power,wait);	
		HAL_Delay(5);
	}
}

void Snake_Front_Mine4(void)
{
	t += 0.05;
	float A_V2 = 30*(3.14/180);
	int speed = 5;
  for(int i=1,j=2;i<=15,j<=16;i+=2,j+=2)
	{
		float p_sin = A_V2*sin(t*speed)*RADIAN;
		float p_cos = A_V2*cos(t*speed)*RADIAN;
		FSUS_SetServoAngle(servoUsart,i,p_sin,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,j,p_cos,interval,power,wait);	
		HAL_Delay(5);
	}
}

static float A = -0.5,omiga = 15,k = -2;
void Snake_Front_Mine5(void)
{
	t += 0.05;
	flag++;
/*保留下面两行就会三维形态下原地转圈,不太好确定*/
//	if(flag%15==0){A = -0.5;}
//	else if(flag%15!=0){A = 0.5;}
	for(cnt = 1;cnt <= 16;cnt++)
	{
    theta = A*sin(omiga*t+k*cnt)+0.5;
		angle = theta*RADIAN;
		if(cnt%2==0&&cnt!=1)FSUS_SetServoAngle(servoUsart,cnt,-angle,interval,power,wait);		
		else FSUS_SetServoAngle(servoUsart,cnt,angle,interval,power,wait);
		HAL_Delay(5);
/*保留下面两行可以实现以越过的方式转圈,不太好确定*/
//		if(cnt%4==0)A = A;
//		if(cnt%4!=0&&A>0)A = -A;	
	}
}

void Snake_Zero(void)
{
		FSUS_SetServoAngle(servoUsart,SERVO1,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO3,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO5,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO7,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO9,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO11,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO13,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO15,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO2,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO4,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO6,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO8,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO10,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO12,0,interval,power,wait);	
		FSUS_SetServoAngle(servoUsart,SERVO14,0,interval,power,wait);		
		FSUS_SetServoAngle(servoUsart,SERVO16,0,interval,power,wait);			
	HAL_Delay(150);
}
