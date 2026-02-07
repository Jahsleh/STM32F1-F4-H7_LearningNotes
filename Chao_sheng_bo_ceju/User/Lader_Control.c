#include"Lader_Control.h"
#include"main.h"
#include"stdio.h"
#include"tim.h"
#include"oled.h"
#include"IMU.h"
#include"usart.h"
#include"IMU_Data.h"
#include"can_filter.h"

extern AHRS_Data_Pakage AHRS_paket;
float chushi_weizhi;
Master_Command Lader_Command;
int celiang_juli = 77;
float Juli[11] = {0,0,0,0,0,0,0,0,0,0,0};
float jiaodu[11] = {0,0,0,0,0,0,0,0,0,0,0};
uint32_t CCR_Cnt1,CCR_Cnt2,Period_Cnt,Width;
uint8_t Tri_Flag = 0,End_Flag = 0;
void  Start(void) //启动超声波模块
{
    HAL_GPIO_WritePin(Trig_PIN_GPIO_Port,Trig_PIN_Pin,GPIO_PIN_SET); //拉高
    delay_us(10);          //15us延时
    HAL_GPIO_WritePin(Trig_PIN_GPIO_Port,Trig_PIN_Pin,GPIO_PIN_RESET);  //拉低
}

/*	
	Q:过程噪声，Q增大，动态响应变快，收敛稳定性变坏
	R:测量噪声，R增大，动态响应变慢，收敛稳定性变好	
*/
#define KALMAN_Q1        0.02
#define KALMAN_R1        20.0000
/*           卡尔曼对三个轴加速度进行滤波处理           */
static double KalmanFilter(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
   p_mid=p_last+Q; //p_mid=p(k|k-1),p_last=p(k-1|k-1),Q=噪声
   kg=p_mid/(p_mid+R); //kg为kalman filter，R为噪声
   x_now=x_mid+kg*(ResrcData-x_mid);//估计出的最优值
                
   p_now=(1-kg)*p_mid;//最优值对应的covariance       
   p_last = p_now; //更新covariance值
   x_last = x_now; //更新系统状态值
   return x_now;                
 }
float juli = 0,temp = 0,temp1 = 0,temp2 = 0,temp3 = 0,temp4 = 0,Two_Point_Lenght = 0;
int i = 0;
void celiang_Start_dan(void)
{
	Start();
	OLED_Showdecimal(60,2,AHRS_paket.Heading*Rad_To_Angle,3,1,16);
	if(End_Flag == 1)
	{
		KalmanFilter(Width,KALMAN_Q1,KALMAN_R1);
		juli = ((float)(Width*170)/10000)-2;
		if((juli>=10&&juli<=celiang_juli))
		{
			if(temp==0)
			{
				if(i>0)
				{
					Two_Point_Lenght = sqrt(((temp1*temp1)+(juli*juli)-2*temp1*juli*acos((temp2-AHRS_paket.Heading*Rad_To_Angle))));
				}
				i++;
				temp = 1;
				temp1 = juli;
				temp2 = AHRS_paket.Heading*Rad_To_Angle;
			}
		}
		else if((juli<10||juli>celiang_juli))
		{
			juli = 0;
			temp = 0;
		}
		OLED_ShowNum(30,4,i,2,16);
		OLED_Showdecimal(70,0,juli,3,3,16);
		OLED_Showdecimal(60,6,Two_Point_Lenght,3,3,16);
		End_Flag = 0;
	}	
}
void celiang_Start_duo(void)
{
	Start();
	OLED_Showdecimal(60,3,AHRS_paket.Heading*Rad_To_Angle,3,3,16);
	if(End_Flag == 1)
	{
		KalmanFilter(Width,KALMAN_Q1,KALMAN_R1);
		juli = ((float)(Width*170)/10000)+3;
		if((juli>=10&&juli<=77))
		{
			if(temp==0)
			{
				Juli[i] = juli;
				jiaodu[i] = AHRS_paket.Heading*Rad_To_Angle;
				if(i>0)
				{
					if(Two_Point_Lenght<temp1)temp1 = Two_Point_Lenght;
					Two_Point_Lenght = sqrt(((Juli[i-1]*Juli[i-1])+(Juli[i]*Juli[i])-2*Juli[i-1]*Juli[i]*acos((jiaodu[i-1]-jiaodu[i]))));
				}
				i++;
				OLED_ShowNum(0,6,i,2,16);
				OLED_Showdecimal(0,3,juli,3,3,16);
				temp = 1;
			}
		}
		else if((juli<10||juli>77))
		{
			juli = 0;
			temp = 0;
			OLED_Showdecimal(0,3,juli,3,3,16);
		}
		OLED_Showdecimal(90,6,temp1,3,3,16);
		if(i>10) i = 0;
		End_Flag = 0;
	}	
}
void Lader_Stop(void)
{
	Lader_Command.Stop = 0x0A;
//	printf("%d\n",Stop);
	HAL_UART_Transmit(&huart1,&Lader_Command.Stop,1,0xff);
}

void Lader_Go(uint8_t Speed)
{
	HAL_UART_Transmit(&huart1,&Speed,1,0xff);;
}
static uint8_t flag1 = 0;

void Lader_Celiang_Zhouqi(uint8_t Speed)
{
	if(flag1 == 0)
	{
		Lader_Go(Speed);
		flag1++;
	}
	else if(flag1 > 20 && (angle.yaw<0.9&&angle.yaw>-0.9))
	{
		Lader_Stop();
	}
}

uint8_t KEY_Scan(uint8_t mode)
{
    static u8 key_up=1;     //按键松开标志
    if(mode==1)key_up=1;    //支持连按
    if(key_up&&(HAL_GPIO_ReadPin(Trig_PIN_GPIO_Port,GPIO_PIN_15)==0))
    {
				HAL_Delay(10);
        key_up=0;
        if(HAL_GPIO_ReadPin(Trig_PIN_GPIO_Port,GPIO_PIN_15)==0)       return 0x0A;
    }
		else if(HAL_GPIO_ReadPin(Trig_PIN_GPIO_Port,GPIO_PIN_15)==1)key_up=1;
    return 0;   //无按键按下
}
