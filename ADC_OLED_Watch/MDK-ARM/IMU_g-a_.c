unsigned char Sample_X;
unsigned char Sample_Y;
unsigned char Sample_Z;
unsigned char countx,county ;
#define g 9.8
#define time 0.25
signed int accelerationx[2], accelerationy[2],accelerationxz[2];
signed int velocityx[2], velocityy[2],velocityx[2];
signed int positionX[2];
signed int positionY[2];
signed int positionZ[2];
unsigned char direction;
unsigned int sstatex,sstatey,sstatez;
void Calibrate(void);
void movement_end_check(void);
void position(void);
int main (void)
{
 while(1)
 {
 position();
 }
}
/*******************************************************************************
校准程序的目的是获得参考阈值的数值。
它由1024个平均无移动条件的样品组成。
********************************************************************************/
void Calibrate(void)
{
 unsigned int count1;
 count1 = 0;
 while(count1<200); //   200次  n=0.5/(1/400hz)
 {
 sstatex = sstatex + Sample_X; //   积累样本
 sstatey = sstatey + Sample_Y;
 sstatez = sstatez + Sample_Z;
 count1++;
 }
 sstatex=sstatex/200; //   除以200求平均值 
 sstatey=sstatey/200;
}
/******************************************************************************************
这个功能允许运动结束检测。如果一定数量的加速度样本等于零我们可以假设运动已经停止。积累误差产生的速度
通过重置速度变量来消除计算。这将停止位置增量大大消除了位置误差。
******************************************************************************************/
void movement_end_check(void)
{
 if (accelerationx[1]==0)   //我们计算等于 cero 的加速度样本数
 { countx++;}
 else { countx =0;}
 if (countx>=25)       //如果这个数字超过25我们可以假设运动已经停止
 {
 velocityx[1]=0;
 velocityx[0]=0;
 }
 if (accelerationy[1]==0)     //我们对 y 轴也做同样的处理
 { county++;}
 else { county =0;}
 if (county>=25)
 {
 velocityy[1]=0;
 velocityy[0]=0;
 }
}
/*****************************************************************************************/
/******************************************************************************************
这个函数通过积分加速度到一个成比例的位置加速度数据两次。它也调整灵敏度乘以“ positionX”和
“ positionY”变量。
这种积分算法带有误差，误差在“最终检查”中得到补偿子程序。更快的采样频率意味着更少的错误，但需要更多的内存
同样的过程也适用于 x 轴和 y 轴。
*****************************************************************************************/
void position(void)
{
unsigned char count2 ;
count2=0;
 while (count2<100);      //加速度样本的100个和
 {
 accelerationx[1]=accelerationx[1] + Sample_X;      //噪声衰减过滤程序
 accelerationy[1]=accelerationy[1] + Sample_Y;      //计算了64个样本的平均值
 accelerationz[1]=accelerationz[1] + Sample_Z;
//average represents the acceleration of  平均数表示
//an instant  一瞬间
 count2++;
 }
 accelerationx[1]= accelerationx[1]/100;                   //“组织 ”以64分领先
 accelerationy[1]= accelerationy[1]/100;
 accelerationz[1]= accelerationz[1]/100;
 accelerationx[1] = accelerationx[1] - (int)sstatex;       //消除零基准,加速度数据的偏移量
 accelerationy[1] = accelerationy[1] - (int)sstatey;       //来获得正面和负面的信息,acceleration  加速度
 accelerationz[1] = accelerationz[1] - (int)sstatez;
 if ((accelerationx[1] <=3)&&(accelerationx[1] >= -3))       //应用了区分窗口,机械滤波窗口
 {accelerationx[1] = 0;}        //X 轴加速度
 //variable  变量
 if ((accelerationy[1] <=3)&&(accelerationy[1] >= -3))
 {accelerationy[1] = 0;}
 if ((accelerationz[1] <=3)&&(accelerationz[1] >= -3))       //应用了区分窗口,机械滤波窗口
 {accelerationz[1] = 0;}        //X 轴加速度
 accelerationx[1]*=g;      //变成真实物理量
 accelerationy[1]*=g;
 accelerationz[1]*=g;
 //求x方向的速度  高中物理公式：v=u+at
velocityx[1]= velocityx[0]+ accelerationx[0]*time;
 //求x方向的位移  高中物理公式：x=ut+1/2at*t
positionX[1]= positionX[0] + velocityx[0]*time + accelerationx[0]*pow(time,2)>>1;
 //求y方向的速度  高中物理公式：v=u+at
velocityy[1] = velocityy[0] + accelerationy[0]*time;
 //求y方向的位移  高中物理公式：x=ut+1/2at*t
positionY[1] = positionY[0] + velocityy[0]*time + accelerationy[0]*pow(time,2)>>1;
 //求z方向的速度  高中物理公式：v=u+at
 velocityx[1]= velocityx[0]+ accelerationx[0]*time;
 //求z方向的位移  高中物理公式：x=ut+1/2at*t
 positionY[1] = positionY[0] + velocityy[0]*time + accelerationy[0]*pow(time,2)>>1;
 accelerationx[0] = accelerationx[1];     //必须发送当前的加速值到前一个加速度
 accelerationy[0] = accelerationy[1];     //变量来引入新的
 accelerationz[0] = accelerationz[1];
 velocityx[0] = velocityx[1];       //速度变量也是如此
 velocityy[0] = velocityy[1];
 velocityz[0] = velocityz[1];
}
/*****************************************************************************************/