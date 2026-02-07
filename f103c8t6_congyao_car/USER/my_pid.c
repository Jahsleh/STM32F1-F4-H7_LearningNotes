#include"my_pid.h"


typedef struct
{
	float target_val;   //目标值
	float err;          //偏差值
	float err_last;     //上一个偏差值
	float Kp,Ki,Kd;     //比例、积分、微分系数
	float integral;     //积分值
	float output_val;   //输出值
}My_PID;

float Position_KP=0,Position_KI=0,Position_KD=0,Velocity_KP=-0.001,Velocity_KI=0;      //PID系数
int Moto;                                             //电机PWM变量
My_PID pid_speed;

/**************************************************************************
函数功能：绝对值函数
入口参数：int
返回  值：unsigned int
**************************************************************************/
int myabs(int a)
{ 		   
	  int temp;
		if(a<0)  temp=-a;  
	  else temp=a;
	  return temp;
}
/**************************************************************************
函数功能：赋值给PWM寄存器
入口参数：左轮PWM、右轮PWM
返回  值：无
**************************************************************************/
void Set_Pwm_go(int moto1,int moto2)
{
    	if(moto1<-850)
			{
		    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);	
			}
			else if(moto1>850)
			{
		    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);		
			}
			else 
			{
				moto1 = 2000;
			  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);
			}
    	if(moto2<-850)
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);			
			}
			else if(moto2>850)
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);					
			}
			else
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);					
				moto2 = 2000;
			}
		  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,myabs(moto1));	
	    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,myabs(moto2));		
}

void Set_Pwm_back(int moto1,int moto2)
{
    	if(moto1<-500)
			{
		    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);	
			}
			else if(moto1>-500)
			{
		    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_RESET);		
			}
			else 
			{
				moto1 = 2500;
			  HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_11, GPIO_PIN_SET);
			}
    	if(moto2<-500)
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_SET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_RESET);			
			}
			else if(moto2>-500)
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);					
			}
			else
			{
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_14, GPIO_PIN_RESET);			
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_15, GPIO_PIN_SET);					
				moto2 = 2500;
			}
		  __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,myabs(moto1));	
	    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_2,myabs(moto2));		
}
/**************************************************************************
函数功能：限制PWM赋值 
入口参数：无
返回  值：无
**************************************************************************/
float Xianfu_Pwm(float output)
{	
	  int Amplitude=7200;    //===PWM满幅是7200 限制在7200
    if(output<-Amplitude) output=-Amplitude;	
		if(output>Amplitude)  output=Amplitude;	
	  return output;
}
/**************************************************************************
函数功能：增量PI控制器
入口参数：编码器测量值，目标速度
返回  值：电机PWM
根据增量式离散PID公式 
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)代表本次偏差 
e(k-1)代表上一次的偏差  以此类推 
pwm代表增量输出
在我们的速度控制闭环系统里面，只使用PI控制
pwm+=Kp[e（k）-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI (int Encoder,int Target)
{ 	
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder;                                  //计算偏差
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;   //增量式PI控制器
	 Last_bias=Bias;	                                     //保存上一次偏差 
	 return Pwm;                                           //增量输出
}
/**************************************************************************
函数功能：位置式PID控制器
入口参数：编码器测量位置信息，目标位置
返回  值：电机PWM
根据位置式离散PID公式 
pwm=Kp*e(k)+Ki*∑e(k)+Kd[e（k）-e(k-1)]
e(k)代表本次偏差 
e(k-1)代表上一次的偏差  
∑e(k)代表e(k)以及之前的偏差的累积和;其中k为1,2,,k;
pwm代表输出
**************************************************************************/
int Position_PID (int Encoder,int Target)
{ 	
	 static float Bias,Pwm,Integral_bias,Last_Bias;
	 Bias=Target-Encoder;                                  //计算偏差
	 Integral_bias+=Bias;	                                 //求出偏差的积分
	 if(Integral_bias>100000) Integral_bias=100000;
	 if(Integral_bias<-100000) Integral_bias=-100000;
	 Pwm=Position_KP*Bias+Position_KI*Integral_bias/10+Position_KD*(Bias-Last_Bias);       //位置式PID控制器
	 Last_Bias=Bias;                                       //保存上一次偏差 
	 return Pwm;                                           //增量输出
}

float PID_realize(float actual_val,int target)
{
	pid_speed.target_val = target;
	pid_speed.Kp = 30; 
	pid_speed.Ki = 0;    
	pid_speed.Kd = 20;
	/*计算目标值与实际值的误差*/
	pid_speed.err = pid_speed.target_val - actual_val;
	
	/*积分项*/
	pid_speed.integral += pid_speed.err;

	/*PID算法实现*/
	pid_speed.output_val = pid_speed.Kp * pid_speed.err + 
				     pid_speed.Ki * pid_speed.integral + 
				     pid_speed.Kd * (pid_speed.err - pid_speed.err_last);

	/*误差传递*/
	pid_speed.err_last = pid_speed.err;

	/*返回当前实际值*/
	return pid_speed.output_val;
}

float my_filter(int new_value)
{
	static float last_value = 0,diretion = 0;
	diretion = 0.007*last_value + (1-0.007)*new_value;
	last_value = new_value;
	return diretion;
}

float Med_Angle=0;//机械中值--能使得小车真正平衡住的角度。
float
	Vertical_Kp=-0.1,	//直立环KP、KD
	Vertical_Kd=-0.05;
float
	Velocity_Kp=-0.5,	//速度环KP、KI
	Velocity_Ki=-0.0025;

/*********************
循迹环PD控制器：Kp*Ek+Kd*Ek_D

入口：期望角度、真实角度
出口：循迹环输出
*********************/
int Vertical(float Med,float Angle)
{
	int PWM_out,error = 0,last_error = 0;
	error = (Med - Angle);
	PWM_out=Vertical_Kp*error+Vertical_Kd*(error-last_error);//【1】
	last_error = error;
	return PWM_out;
}



/*********************
速度环PI：Kp*Ek+Ki*Ek_S
*********************/
int Velocity(int encoder_left,int encoder_right)
{
	static int PWM_out,Encoder_Err,Encoder_S,EnC_Err_Lowout,EnC_Err_Lowout_last;//【2】
	float a=0.7;//【3】
	
	//1.计算速度偏差
	Encoder_Err=(encoder_left+encoder_right)-0;//舍去误差
	//2.对速度偏差进行低通滤波
	//low_out=(1-a)*Ek+a*low_out_last;
	EnC_Err_Lowout=(1-a)*Encoder_Err+a*EnC_Err_Lowout_last;//使得波形更加平滑，滤除高频干扰，防止速度突变。
	EnC_Err_Lowout_last=EnC_Err_Lowout;//防止速度过大的影响直立环的正常工作。
	//3.对速度偏差积分，积分出位移
	Encoder_S+=EnC_Err_Lowout;//【4】
	//4.积分限幅
	Encoder_S=Encoder_S>5000?5000:(Encoder_S<(-5000)?(-5000):Encoder_S);
	//5.速度环控制输出计算
	PWM_out=Velocity_Kp*EnC_Err_Lowout+Velocity_Ki*Encoder_S;//【5】
	return PWM_out;
}
