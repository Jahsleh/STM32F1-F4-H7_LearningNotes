#include<stdio.h>
#include<math.h>
#define g 9.8
#define time 0.25
unsigned char Sample_X;
unsigned char Sample_Y;
unsigned char Sample_Z;
unsigned char countx,county,countz ;
signed int accelerationx[2], accelerationy[2],accelerationz[2];
signed int velocityx[2], velocityy[2],velocityz[2];
signed int positionX[2];
signed int positionY[2];
signed int positionZ[2];
unsigned char direction;
unsigned int sstatex,sstatey,sstatez;
void Calibrate(void);
void movement_end_check(void);
void position(void);
void implement (void)
{
 while(1)
 {
 position();
 }
}
/*******************************************************************************
校准程序的目的是获得零参考值。
它由800个平均无移动状态下的样品组成。
********************************************************************************/
void Calibrate(void)    //校准
{
 unsigned int count1;
 count1 = 0;
 while(count1<800)      //800次  n=2/(1/400hz)
 {
 sstatex = sstatex + Sample_X; //   积累样本
 sstatey = sstatey + Sample_Y;
 sstatez = sstatez + Sample_Z;
 count1++;
 }
 sstatex=sstatex/800; //   除以800求平均值 
 sstatey=sstatey/800;
 sstatez=sstatez/800;
}
/******************************************************************************************
这个功能允许运动结束检测。如果一定数量的加速度样本等于零我们可以假设运动已经停止。积累误差产生的速度
通过重置速度变量来消除计算。这将停止位置增量大大消除了位置误差。
******************************************************************************************/
void movement_end_check(void)    //移动结束检查
{
 if (accelerationx[1]==0)   //我们计算等于0的加速度样本数
 { countx++;}
 else { countx =0;}
 if (countx>=25)       //如果这个数字超过25可以假设运动已经停止
 {
 velocityx[1]=0;
 velocityx[0]=0;
 }
 if (accelerationy[1]==0)     //y轴
 { county++;}
 else { county =0;}
 if (county>=25)
 {
 velocityy[1]=0;
 velocityy[0]=0;
 }
 if (accelerationz[1]==0)     //z轴
 { countz++;}
 else { countz =0;}
 if (countz>=25)
 {
 velocityz[1]=0;
 velocityz[0]=0;
 }
}
/******************************************************************************************
这个函数通过积分（也可以说是高中物理公式）,更快的采样频率意味着更少的错误。
*****************************************************************************************/
void position(void)
{
unsigned char count2 ;
count2=0;
 while (count2<100)      //加速度样本的100个和
 {
 accelerationx[1]=accelerationx[1] + Sample_X;      //简单滤波算法
 accelerationy[1]=accelerationy[1] + Sample_Y;      //计算了100个样本的平均值
 accelerationz[1]=accelerationz[1] + Sample_Z;
 count2++;
 }
 accelerationx[1]= accelerationx[1]/100;                   //除以100计算出平均值
 accelerationy[1]= accelerationy[1]/100;
 accelerationz[1]= accelerationz[1]/100;
 accelerationx[1] = accelerationx[1] - (int)sstatex;       //消除零基准,加速度数据的偏移量
 accelerationy[1] = accelerationy[1] - (int)sstatey;
 accelerationz[1] = accelerationz[1] - (int)sstatez;
 if ((accelerationx[1] <=3)&&(accelerationx[1] >= -3))       //机械滤波窗口
 {accelerationx[1] = 0;}        //X 轴加速度
 if ((accelerationy[1] <=3)&&(accelerationy[1] >= -3))
 {accelerationy[1] = 0;}				//Y 轴加速度
 if ((accelerationz[1] <=3)&&(accelerationz[1] >= -3))
 {accelerationz[1] = 0;}        //Z 轴加速度
 accelerationx[1]*=g;      //变成真实物理量（有点不太懂）
 accelerationy[1]*=g;
 accelerationz[1]*=g;
 //求x方向的速度  高中物理公式：v=u+at
velocityx[1]= velocityx[0]+ accelerationx[0]*time;
 //求x方向的位移  高中物理公式：x=ut+1/2at*t
positionX[1]= positionX[0] + velocityx[0]*time + accelerationx[0]*pow(time,2)/2;
 //y轴
velocityy[1] = velocityy[0] + accelerationy[0]*time;
 //y轴
positionY[1] = positionY[0] + velocityy[0]*time + accelerationy[0]*pow(time,2)/2;
 //z轴
 velocityx[1]= velocityx[0]+ accelerationx[0]*time;
 //z轴
 positionY[1] = positionY[0] + velocityy[0]*time + accelerationy[0]*pow(time,2)/2;
 accelerationx[0] = accelerationx[1];     //必须发送当前的加速值到前一个加速度
 accelerationy[0] = accelerationy[1];
 accelerationz[0] = accelerationz[1];
 velocityx[0] = velocityx[1];       //速度变量也一样
 velocityy[0] = velocityy[1];
 velocityz[0] = velocityz[1];
 movement_end_check();
}
