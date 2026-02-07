#include "IMU.h"
#include"MPU9250.h"

MPU9250_Date Real_Acc;
MPU9250_Date Real_Gyro;
MPU9250_Date Real_Meg;
MPU9250_Date Angle;
MPU9250_Date Acc_Angle;
MPU9250_Date Gyro_Angle;
MPU9250_Date Meg_Angle;
struct _angle angle;

/*	
	Q:过程噪声，Q增大，动态响应变快，收敛稳定性变坏
	R:测量噪声，R增大，动态响应变慢，收敛稳定性变好	
*/
#define KALMAN_Q        0.02
#define KALMAN_R        6.0000
/*           卡尔曼对三个轴加速度进行滤波处理           */
static double KalmanFilter_x_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
static double KalmanFilter_y_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
static double KalmanFilter_z_acc(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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

 
 /*           卡尔曼对三个轴加速度进行滤波处理           */
static double KalmanFilter_x_meg(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
static double KalmanFilter_y_meg(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
static double KalmanFilter_z_meg(const double ResrcData,double ProcessNiose_Q,double MeasureNoise_R)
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
 
//   快速求平方根倒数
float Q_rsqrt(float number)
{
	long i;
	float x2, y;
	const float threehalfs = 1.5F;
 
	x2 = number * 0.5F;
	y  = number;
	i  = * ( long * ) &y;                      
	i  = 0x5f3759df - ( i >> 1 );               
	y  = * ( float * ) &i;
	y  = y * ( threehalfs - ( x2 * y * y ) );   // 1st iteration （第一次牛顿迭代）
	return y;
} 
//  求float型数据绝对值
float FL_ABS(float x)
{
   if(x < 0)  return -x;
	 else return x; 
}
/*   采用三角函数的泰勒展开式 求近似值*/
float COS(float x)
{
	float result;
  result = 1 - x * x/2;
	return result; 
}

float SIN(float y)
{
	float result;
  result = y - y * y * y /6;
	return result; 
}
/***********************************************
  * @brief  可变增益自适应参数
  * @param  None
  * @retval None
************************************************/
float VariableParameter(float error)
{
	float  result = 0;
	
	if(error < 0)
	{
	   error = -error;
	}
  if(error >0.8f)
	{
	   error = 0.8f;
	}
	result = 1 - 1.28 * error;
	if(result < 0)
	{
	   result = 0;
	}
	return result;
}
/*************************************/

void Prepare_Data(MPU9250_Date* GetDate,MPU9250_Date* OffSet_Acc,MPU9250_Date* OffSet_Gyro,\
	MPU9250_Date* OffSet_Meg,MPU9250_Date* Real_Acc,MPU9250_Date* Real_Gyro,MPU9250_Date* Real_Meg)
{
	MPU9250_GetData(GetDate->AccData,GetDate->MagData,GetDate->GyroDate);		//获取IMU原始数据
	
	GetDate->AccData[0] = KalmanFilter_x_acc(GetDate->AccData[0],KALMAN_Q,KALMAN_R);  // ACC X轴卡尔曼滤波
	GetDate->AccData[1] = KalmanFilter_y_acc(GetDate->AccData[1],KALMAN_Q,KALMAN_R);  // ACC Y轴卡尔曼滤波
	GetDate->AccData[2] = KalmanFilter_z_acc(GetDate->AccData[2],KALMAN_Q,KALMAN_R);  // ACC Z轴卡尔曼滤波
	
	Real_Acc->X = ((float)GetDate->AccData[0] - OffSet_Acc->X) * Acc_Gain * G;   //真实加速度
	Real_Acc->Y = ((float)GetDate->AccData[1] - OffSet_Acc->Y) * Acc_Gain * G;
	Real_Acc->Z = ((float)GetDate->AccData[2] - OffSet_Acc->Z) * Acc_Gain * G;	
  Real_Gyro->X = ((float)GetDate->GyroDate[0] - OffSet_Gyro->X) * Gyro_Gr;   //真实角速度
  Real_Gyro->Y = ((float)GetDate->GyroDate[1] - OffSet_Gyro->Y) * Gyro_Gr;
  Real_Gyro->Z = ((float)GetDate->GyroDate[2] - OffSet_Gyro->Z) * Gyro_Gr;	

	GetDate->MagData[0] = KalmanFilter_x_meg(GetDate->MagData[0],KALMAN_Q,KALMAN_R);
	GetDate->MagData[1] = KalmanFilter_y_meg(GetDate->MagData[1],KALMAN_Q,KALMAN_R);
	GetDate->MagData[2] = KalmanFilter_z_meg(GetDate->MagData[2],KALMAN_Q,KALMAN_R);	
//  printf("%d,%d,%d\n",GetDate->MagData[0],GetDate->MagData[1],GetDate->MagData[2]);
//	Low_Filter_Meg(GetDate);
	OffSet_Meg->X = (GetDate->MagData[0] * Meg_Gain) - MagOffset_x;    //磁力计原始数据减去零飘
	OffSet_Meg->Y = (GetDate->MagData[1] * Meg_Gain) - MagOffset_y;
	OffSet_Meg->Z = (GetDate->MagData[2] * Meg_Gain) - MagOffset_z;	

	Real_Meg->X = offset_app_0*OffSet_Meg->X + offset_app_1*OffSet_Meg->Y + offset_app_2*OffSet_Meg->Z;     //磁力计椭球拟合
	Real_Meg->Y = offset_app_1*OffSet_Meg->X + offset_app_3*OffSet_Meg->Y + offset_app_4*OffSet_Meg->Z;
	Real_Meg->Z = offset_app_2*OffSet_Meg->X + offset_app_4*OffSet_Meg->Y + offset_app_5*OffSet_Meg->Z;		
	
	IMUupdate(Real_Gyro->X,Real_Gyro->Y,Real_Gyro->Z,Real_Acc->X,Real_Acc->Y,Real_Acc->Z,Real_Meg->X,Real_Meg->Y,Real_Meg->Z);
}

float qa0, qa1, qa2, qa3;
#define Kp 0.8f                        // proportional gain governs rate of convergence to accelerometer/magnetometer
#define Ki 0.0015f                     // integral gain governs rate of convergence of gyroscope biases
#define halfT 0.00125f                 // 采样周期的一半  本程序 2.5MS 采集一次  所以 halfT是1.25MS

float q0 = 1, q1 = 0, q2 = 0, q3 = 0;    // quaternion elements representing the estimated orientation
float exInt = 0, eyInt = 0, ezInt = 0;    // scaled integral error

void IMUupdate(float gx, float gy, float gz, float ax, float ay, float az,float mx, float my, float mz)
{
  float norm;
//	int16_t Xr,Yr;
  float vx, vy, vz;// wx, wy, wz;
  float ex, ey, ez;

  // 先把这些用得到的值算好
  float q0q0 = q0*q0;
  float q0q1 = q0*q1;
  float q0q2 = q0*q2;
    float q0q3 = q0*q3;//
  float q1q1 = q1*q1;
    float q1q2 = q1*q2;//
  float q1q3 = q1*q3;
  float q2q2 = q2*q2;
  float q2q3 = q2*q3;
  float q3q3 = q3*q3;
	
	if(ax*ay*az==0)
 		return;
		
  norm = Q_rsqrt(ax*ax + ay*ay + az*az);       //acc数据归一化
  ax = ax *norm;
  ay = ay * norm;
  az = az * norm;

  // estimated direction of gravity and flux (v and w)              估计重力方向和流量/变迁
  vx = 2*(q1q3 - q0q2);												//四元素中xyz的表示
  vy = 2*(q0q1 + q2q3);
  vz = q0q0 - q1q1 - q2q2 + q3q3 ;

  // error is sum of cross product between reference direction of fields and direction measured by sensors
  ex = (ay*vz - az*vy) ;                           					 //向量外积在相减得到差分就是误差
  ey = (az*vx - ax*vz) ;
  ez = (ax*vy - ay*vx) ;

  exInt = exInt + VariableParameter(ex) * ex * Ki;								  //对误差进行积分
  eyInt = eyInt + VariableParameter(ey) * ey * Ki;
  ezInt = ezInt + VariableParameter(ez) * ez * Ki;
// adjusted gyroscope measurements

  gx = gx + Kp *  VariableParameter(ex) * ex + exInt;	
	gy = gy + Kp *  VariableParameter(ey) * ey + eyInt;	
	gz = gz + Kp *  VariableParameter(ez) * ez + ezInt;	
  								
  // integrate quaternion rate and normalise						   //四元素的微分方程
  q0 = q0 + (-q1*gx - q2*gy - q3*gz)*halfT;
  q1 = q1 + (q0*gx + q2*gz - q3*gy)*halfT;
  q2 = q2 + (q0*gy - q1*gz + q3*gx)*halfT;
  q3 = q3 + (q0*gz + q1*gy - q2*gx)*halfT;

  // normalise quaternion
  norm = Q_rsqrt(q0q0 + q1q1 + q2q2 + q3q3);
  q0 = q0 * norm;
  q1 = q1 * norm;
  q2 = q2 * norm;
  q3 = q3 * norm;

  qa0 = q0;
  qa1 = q1;
  qa2 = q2;
  qa3 = q3;
	
  angle.roll = atan2(2*q2q3 + 2*q0q1, -2*q1q1 - 2*q2q2 + 1); // roll
	angle.pitch = asin(-2*q1q3 + 2*q0q2); // pitch
	
	/*          关于地磁如何进行倾角补偿                       */    
	/*参考  http://baike.baidu.com/view/1239157.htm?fr=aladdin */	
//	Xr = mx * COS(angle.pitch/AtR) + my * SIN(-angle.pitch/AtR) * SIN(-angle.roll/AtR) - mz * COS(angle.roll/AtR) * SIN(-angle.pitch/AtR);
//	Yr = my * COS(angle.roll/AtR) + mz * SIN(-angle.roll/AtR);	
//	angle.yaw = atan2((double)Yr,(double)Xr) * RtA; // yaw 

  angle.yaw = atan2(2*q1q2 + 2*q0q3,-2*q2q2 - 2*q3q3 + 1) * RAD_TO_ANGLE; // yaw 
	angle.roll *= RAD_TO_ANGLE;
	angle.pitch *= RAD_TO_ANGLE;

}

void OffSet_Date(MPU9250_Date* offset_acc,MPU9250_Date* offset_gyro,MPU9250_Date* offset_meg,MPU9250_Date* getdate)
{
//	static float Max_x,Min_x,Max_y,Min_y,Max_z,Min_z;
	MPU9250_GetData(getdate->AccData,getdate->MagData,getdate->GyroDate);
//	Max_x = getdate->MagData[0];
//	Min_x = getdate->MagData[0];
//	Max_y = getdate->MagData[1];
//	Min_y = getdate->MagData[1];
//	Max_z = getdate->MagData[2];
//	Min_z = getdate->MagData[2];	
		while(offset_acc->cnt != 0)
		{
			if(offset_acc->cnt == -1)offset_acc->cnt = 0;
				MPU9250_GetData(getdate->AccData,getdate->MagData,getdate->GyroDate);
			
				offset_acc->X += getdate->AccData[0];   //加速度计采样数据
				offset_acc->Y += getdate->AccData[1];     
				offset_acc->Z += getdate->AccData[2];
			
				offset_gyro->X += getdate->GyroDate[0];   //陀螺仪采样数据
				offset_gyro->Y += getdate->GyroDate[1];
				offset_gyro->Z += getdate->GyroDate[2];	

//			  Max_x = (getdate->GyroDate[0] > Max_x) ? getdate->GyroDate[0]:Max_x;   
//			  Min_x = (getdate->GyroDate[0] < Min_x) ? getdate->GyroDate[0]:Min_x;			
//			  Max_y = (getdate->GyroDate[1] > Max_y) ? getdate->GyroDate[1]:Max_y;
//			  Min_y = (getdate->GyroDate[1] < Min_y) ? getdate->GyroDate[1]:Min_y;
//			  Max_z = (getdate->GyroDate[2] > Max_z) ? getdate->GyroDate[2]:Max_z;
//			  Min_z = (getdate->GyroDate[2] < Min_z) ? getdate->GyroDate[2]:Min_z;		
/*
这里暂时没有用椭球拟合方法，这是简单的先采样200次数据，取最大值和最小值，再除以2的方法			
*/			
				offset_acc->cnt++;
			if(offset_acc->cnt == 200)
		  {
				offset_acc->X = offset_acc->X/200.0;
				offset_acc->Y = offset_acc->Y/200.0;
				offset_acc->Z = offset_acc->Z/200.0 - 2048;   //Z轴加速度计有方向向下大小大概为1G的加速度，在16G量程内是AD值是2048
				offset_gyro->X = offset_gyro->X/200.0;
				offset_gyro->Y = offset_gyro->Y/200.0;
				offset_gyro->Z = offset_gyro->Z/200.0;		
//				offset_meg->X = 0.5f * (Max_x + Min_x);
//				offset_meg->Y = 0.5f * (Max_y + Min_y);
//				offset_meg->Z = 0.5f * (Max_z + Min_z);
				offset_acc->cnt = 0;
		  }
		}
}
/*
*
*低通滤波公式：OUT = IN * K + Last_OUT * (1 - K);
*OUT--->滤波输出，IN---->滤波输入，Last_OUT--->前一个滤波输出，K--->低通滤波常数
*/
void Low_Filter_Meg(MPU9250_Date* getdate)   //低通滤波器
{
	getdate->last_X = 0,getdate->last_Y = 0,getdate->last_Z = 0;
	getdate->MagData[0] = getdate->MagData[0] * K_L_FILTER + (1 - K_L_FILTER) * getdate->last_X;  
	getdate->MagData[1] = getdate->MagData[1] * K_L_FILTER + (1 - K_L_FILTER) * getdate->last_Y;
	getdate->MagData[2] = getdate->MagData[2] * K_L_FILTER + (1 - K_L_FILTER) * getdate->last_Y;	
	
	getdate->last_X = getdate->MagData[0];
	getdate->last_Y = getdate->MagData[1];
	getdate->last_Z = getdate->MagData[2];	
}
void Low_Filter_Acc(MPU9250_Date* getdate)   //低通滤波器
{
	float last_X = 0,last_Y = 0,last_Z = 0;
	getdate->AccData[0] = getdate->AccData[0] * K_L_FILTER + (1 - K_L_FILTER) * last_X;
	getdate->AccData[1] = getdate->AccData[1] * K_L_FILTER + (1 - K_L_FILTER) * last_Y;
	getdate->AccData[2] = getdate->AccData[2] * K_L_FILTER + (1 - K_L_FILTER) * last_Z;	
	
	last_X = getdate->AccData[0];
	last_X = getdate->AccData[1];
	last_X = getdate->AccData[2];	
}
void Get_Angle(void)
{
		MPU9250_GetData(GetDate.AccData,GetDate.MagData,GetDate.GyroDate);		//获取IMU原始数据
		
//	  Low_Filter_Acc(&GetDate);
		Real_Acc.X = ((float)GetDate.AccData[0] - OffSet_Acc.X) * Acc_Gain * G;   //真实加速度
		Real_Acc.Y = ((float)GetDate.AccData[1] - OffSet_Acc.Y) * Acc_Gain * G;		
		Real_Acc.Z = ((float)GetDate.AccData[2] - OffSet_Acc.Z) * Acc_Gain * G;			
		Acc_Angle.X = atan((Real_Acc.X / sqrt(Real_Acc.Y * Real_Acc.Y + Real_Acc.Z * Real_Acc.Z)))*RAD_TO_ANGLE;		//方向余弦矩阵算出来的公式
		Acc_Angle.Y = atan((Real_Acc.Y / sqrt(Real_Acc.X * Real_Acc.X + Real_Acc.Z * Real_Acc.Z)))*RAD_TO_ANGLE;			
/*
		加速度计算角度这样计算也可以，但是个人觉得上面的计算比较好一点，还可以求出真实加速度
		Real_Acc.X = ((float)GetDate.AccData[0] - OffSet_Acc.X) * Acc_Gain;
		Real_Acc.Y = ((float)GetDate.AccData[1] - OffSet_Acc.Y) * Acc_Gain;		
		Real_Acc.Z = ((float)GetDate.AccData[2] - OffSet_Acc.Z) * Acc_Gain;		
    Acc_Angle.X = asin(-Real_Acc.X)*RED_TO_ANGLE;		//方向余弦，跟上面的公式等价的
    Acc_Angle.Z = ((atan(sqrt(Real_Acc.Y*Real_Acc.Y+Real_Acc.X*Real_Acc.X) / Real_Acc.Z))*1800/3.1416)/10.0;  
		//因为重力垂直于Z轴所以无法用加速度计算出来，要用磁力计计算	
*/		
		Real_Gyro.X = ((float)GetDate.GyroDate[0] - OffSet_Gyro.X) * Gyro_Gr;   //真实角速度
		Real_Gyro.Y = ((float)GetDate.GyroDate[1] - OffSet_Gyro.Y) * Gyro_Gr;
		Real_Gyro.Z = ((float)GetDate.GyroDate[2] - OffSet_Gyro.Z) * Gyro_Gr;
		
		Angle.X = K1 * Acc_Angle.X + (1-K1) * (Angle.last_X +  Real_Gyro.Y * T1);   //互补滤波，后面的是陀螺仪角速度的积分
		Angle.Y = K1 * Acc_Angle.Y + (1-K1) * (Angle.last_Y +  Real_Gyro.X * T1);
		Angle.last_X = Angle.X;     //上一次的角度值
		Angle.last_Y = Angle.Y;
		
		Low_Filter_Meg(&GetDate);
		OffSet_Meg.X = (GetDate.MagData[0] * Meg_Gain) - MagOffset_x;    //磁力计原始数据减去零飘
		OffSet_Meg.Y = (GetDate.MagData[1] * Meg_Gain) - MagOffset_y;
		OffSet_Meg.Z = (GetDate.MagData[2] * Meg_Gain) - MagOffset_z;	
 
		Real_Meg.X = offset_app_0*OffSet_Meg.X + offset_app_1*OffSet_Meg.Y + offset_app_2*OffSet_Meg.Z;     //磁力计椭球拟合
		Real_Meg.Y = offset_app_1*OffSet_Meg.X + offset_app_3*OffSet_Meg.Y + offset_app_4*OffSet_Meg.Z;
		Real_Meg.Z = offset_app_2*OffSet_Meg.X + offset_app_4*OffSet_Meg.Y + offset_app_5*OffSet_Meg.Z;	
    Angle.Z = atan(Real_Meg.Y/Real_Meg.X)*RAD_TO_ANGLE;		 //直接用磁力计x，y轴数据算出航向角，听说只在水平面有用

//		Meg_Angle.X = asin(-Real_Acc.X/G);    //本来是通过磁力计算出角度值，再用陀螺仪的角度值求出航向角的全姿态，但是噪声太大，所以放弃了
//		Meg_Angle.Y = atan(Real_Acc.Y/Real_Acc.Z); 
//		Meg_Angle.Z = atan((Real_Meg.Y*cos(Angle.Y)-Real_Meg.Z*sin(Angle.Y))/(Real_Meg.X*cos(Angle.X)\
//		+Real_Meg.Y*sin(Angle.X)*cos(Angle.Y)+Real_Meg.Z*sin(Angle.X)*cos(Angle.Y)))*RAD_TO_ANGLE;
		Angle.Z = Angle.Z * K_L_FILTER + (1-K_L_FILTER)*Angle.last_Z;    //航向角通过低通滤波器输出，因为抖动太大
		Angle.last_Z = Angle.Z;	
}
