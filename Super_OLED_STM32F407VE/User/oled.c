#include "oled.h"
#include "ascii.h"
#include"math.h"
#include"string.h"

uint8_t OLED_GRAM[128][8]; 

void WriteCmd(unsigned char I2C_Command)//写命令
 {
 HAL_I2C_Mem_Write(&hi2c1,OLED0561_ADD,COM,I2C_MEMADD_SIZE_8BIT,&I2C_Command,1,100);
 }
  
void WriteDat(unsigned char I2C_Data)//写数据
 {
  HAL_I2C_Mem_Write(&hi2c1,OLED0561_ADD,DAT,I2C_MEMADD_SIZE_8BIT,&I2C_Data,1,100);
  }
 void OLED_Init(void)
{
 HAL_Delay(100); //这里的延时很重要
 
 WriteCmd(0xAE); //display off
 WriteCmd(0x20); //Set Memory Addressing Mode 
 WriteCmd(0x10); //00,Horizontal Addressing Mode;01,Vertical Addressing Mode;10,Page Addressing Mode (RESET);11,Invalid
 WriteCmd(0xb0); //Set Page Start Address for Page Addressing Mode,0-7
 WriteCmd(0xc8); //Set COM Output Scan Direction
 WriteCmd(0x00); //---set low column address
 WriteCmd(0x10); //---set high column address
 WriteCmd(0x40); //--set start line address
 WriteCmd(0x81); //--set contrast control register
 WriteCmd(0xff); //亮度调节 0x00~0xff
 WriteCmd(0xa1); //--set segment re-map 0 to 127
 WriteCmd(0xa6); //--set normal display
 WriteCmd(0xa8); //--set multiplex ratio(1 to 64)
 WriteCmd(0x3F); //
 WriteCmd(0xa4); //0xa4,Output follows RAM content;0xa5,Output ignores RAM content
 WriteCmd(0xd3); //-set display offset
 WriteCmd(0x00); //-not offset
 WriteCmd(0xd5); //--set display clock divide ratio/oscillator frequency
 WriteCmd(0xf0); //--set divide ratio
 WriteCmd(0xd9); //--set pre-charge period
 WriteCmd(0x22); //
 WriteCmd(0xda); //--set com pins hardware configuration
 WriteCmd(0x12);
 WriteCmd(0xdb); //--set vcomh
 WriteCmd(0x20); //0x20,0.77xVcc
 WriteCmd(0x8d); //--set DC-DC enable
 WriteCmd(0x14); //
 WriteCmd(0xaf); //--turn on oled panel
}

void OLED_SetPos(unsigned char x, unsigned char y) //设置起始点坐标
{ 
 WriteCmd(0xb0+y);
 WriteCmd(((x&0xf0)>>4)|0x10);
 WriteCmd((x&0x0f)|0x01);
}

void OLED_Fill(unsigned char fill_Data)//全屏填充
{
 unsigned char m,n;
 for(m=0;m<8;m++)
 {
  WriteCmd(0xb0+m);  //page0-page1
  WriteCmd(0x00);  //low column start address
  WriteCmd(0x10);  //high column start address
  for(n=0;n<128;n++)
   {
    WriteDat(fill_Data);
   }
 }
}


void OLED_CLS(void)//清屏
{
 OLED_Fill(0x00);
}

void OLED_ON(void)
{
 WriteCmd(0X8D);  //设置电荷泵
 WriteCmd(0X14);  //开启电荷泵
 WriteCmd(0XAF);  //OLED唤醒
}

void OLED_OFF(void)
{
 WriteCmd(0X8D);  //设置电荷泵
 WriteCmd(0X10);  //关闭电荷泵
 WriteCmd(0XAE);  //OLED休眠
}

// Parameters     : x,y -- 起始点坐标(x:0~127, y:0~7); ch[] -- 要显示的字符串; TextSize -- 字符大小(1:6*8 ; 2:8*16)
// Description    : 显示codetab.h中的ASCII字符,有6*8和8*16可选择
void OLED_ShowStr(unsigned char x, unsigned char y, unsigned char ch[], unsigned char TextSize)
{
 unsigned char c = 0,i = 0,j = 0;
 switch(TextSize)
 {
  case 1:
  {
   while(ch[j] != '\0')
   {
    c = ch[j] - 32;
    if(x > 126)
    {
     x = 0;
     y++;
    }
    OLED_SetPos(x,y);
    for(i=0;i<6;i++)
     WriteDat(F6x8[c][i]);
    x += 6;
    j++;
   }
  }break;
  case 2:
  {
   while(ch[j] != '\0')
   {
    c = ch[j] - 32;
    if(x > 120)
    {
     x = 0;
     y++;
    }
    OLED_SetPos(x,y);
    for(i=0;i<8;i++)
     WriteDat(F8X16[c*16+i]);
    OLED_SetPos(x,y+1);
    for(i=0;i<8;i++)
     WriteDat(F8X16[c*16+i+8]);
    x += 8;
    j++;
   }
  }break;
 }
}

// Parameters     : x,y -- 起始点坐标(x:0~127, y:0~7); N:汉字在.h中的索引
// Description    : 显示ASCII_8x16.h中的汉字,16*16点阵
void OLED_ShowCN_temp(unsigned char x, unsigned char y,unsigned char N)
{
	
 unsigned char wm=0;
 unsigned int  adder=32*N;
	
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Temper[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Temper[adder]);
  adder += 1;
 }
}

void OLED_ShowCN_XDU(unsigned char x, unsigned char y,unsigned char N)
{
	
 unsigned char wm=0;
 unsigned int  adder=32*N;
	
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(XDU[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(XDU[adder]);
  adder += 1;
 }
}

void OLED_ShowCN_DS(unsigned char x, unsigned char y, unsigned char N)
{
 unsigned char wm=0;
 unsigned int  adder=32*N;
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(diansai[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(diansai[adder]);
  adder += 1;
 }
}

void OLED_ShowCN_Year(unsigned char x, unsigned char y, unsigned char N)
{
 unsigned char wm=0;
 unsigned int  adder=32*N;
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Year[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Year[adder]);
  adder += 1;
 }
}

void OLED_ShowCN_Month(unsigned char x, unsigned char y, unsigned char N)
{
 unsigned char wm=0;
 unsigned int  adder=32*N;
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Month[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Month[adder]);
  adder += 1;
 }
}

void OLED_ShowCN_Day(unsigned char x, unsigned char y, unsigned char N)
{
 unsigned char wm=0;
 unsigned int  adder=32*N;
 OLED_SetPos(x , y);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Day[adder]);
  adder += 1;
 }
 OLED_SetPos(x,y + 1);
 for(wm = 0;wm < 16;wm++)
 {
  WriteDat(Day[adder]);
  adder += 1;
 }
}
//   这是自己写的显示中文字符串的函数，要先把中文字符串“共阴——列行式——逆向输出”取字模后存入ascll.h相应的位置(连续存入)
//   传入参数分别为：
//   x:起始横坐标  
//   y:纵坐标(填入0-7)  
//   begin:填入的中文字符串的第一个字在我们ascll.c字库里面的序号  
//   num:我们要填写几个字
//   比如要填“测试”，取完字模存入后这两个字在字库中序号为0,1,横坐标0，纵坐标第二行，就填：x：0，y：2，begin：0，num：2
void OLED_ShowCN_STR_temp(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_temp(i*16+x,y,i+begin);}    //OLED显示标题
}

void OLED_ShowCN_STR_XDU(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_XDU(i*16+x,y,i+begin);}    //OLED显示标题
}

void OLED_ShowCN_STR_DS2021(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_DS(i*16+x,y,i+begin);}    //OLED显示标题
}

void OLED_ShowCN_STR_Year(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_Year(i*16+x,y,i+begin);}    //OLED显示标题
}

void OLED_ShowCN_STR_Month(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_Month(i*16+x,y,i+begin);}    //OLED显示标题
}

void OLED_ShowCN_STR_Day(u8 x , u8 y , u8 begin , u8 num)
{
 u8 i;
 for(i=0;i<num;i++){OLED_ShowCN_Day(i*16+x,y,i+begin);}    //OLED显示标题
}
// Parameters     : x0,y0 -- 起始点坐标(x0:0~127, y0:0~7); x1,y1 -- 起点对角线(结束点)的坐标(x1:1~128,y1:1~8)
// Description    : 显示BMP位图
void OLED_DrawBMP(unsigned char x0,unsigned char y0,unsigned char x1,unsigned char y1,unsigned char BMP[])
{
 unsigned int j=0;
 unsigned char x,y;

  if(y1%8==0)
  y = y1/8;
  else
  y = y1/8 + 1;
 for(y=y0;y<y1;y++)
 {
  OLED_SetPos(x0,y);
    for(x=x0;x<x1;x++)
  {
   WriteDat(BMP[j++]);
  }
 }
}

void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 Char_Size)
{       
 unsigned char c=0,i=0; 
  c=chr-' ';//得到偏移后的值   
  if(x>128-1){x=0;y=y+2;}
  if(Char_Size ==16)
   {
   OLED_SetPos(x,y); 
   for(i=0;i<8;i++)
   WriteDat(F8X16[c*16+i]);
   OLED_SetPos(x,y+1);
   for(i=0;i<8;i++)
   WriteDat(F8X16[c*16+i+8]);
   }
   else { 
    OLED_SetPos(x,y);
    for(i=0;i<6;i++)
    WriteDat(F6x8[c][i]);
    
   }
}
u32 oled_pow(u8 m,u8 n)
{
 u32 result=1;  
 while(n--)result*=m;    
 return result;
} 
//显示多个数字
//x,y :起点坐标  
//len :数字的位数
//size:字体大小 字体大小是16的时候是大字体，其他数字便是小字体
//mode:模式 0,填充模式;1,叠加模式
//num:数值(0~4294967295);      
void OLED_ShowNum(u8 x,u8 y,u32 num,u8 len,u8 size2)
{          
 u8 t,temp;
 u8 enshow=0;         
 for(t=0;t<len;t++)
 {
  temp=(num/oled_pow(10,len-t-1))%10;
  if(enshow==0&&t<(len-1))
  {
   if(temp==0)
   {
    OLED_ShowChar(x+(size2/2)*t,y,' ',size2);
    continue;
   }else enshow=1; 
  }
   OLED_ShowChar(x+(size2/2)*t,y,temp+'0',size2); 
 }
}
//z_len为整数显示位数，f_len为小数显示位数，size2为字体大小
void OLED_Showdecimal(u8 x,u8 y,float num,u8 z_len,u8 f_len,u8 size2)
{         	
	u8 t,temp;
	u8 enshow;
	int z_temp,f_temp;      
	z_temp=(int)num;
	//整数部分
	for(t=0;t<z_len;t++)
	{
		temp=(z_temp/oled_pow(10,z_len-t-1))%10;
		if(enshow==0 && t<(z_len-1))
		{
			if(temp==0)
			{
				OLED_ShowChar(x+(size2/2)*t,y,' ',size2);
				continue;
			}
			else
			enshow=1;
		}
		OLED_ShowChar(x+(size2/2)*t,y,temp+'0',size2); 
	}
	//小数点
	OLED_ShowChar(x+(size2/2)*(z_len),y,'.',size2); 
	
	f_temp=(int)((num-z_temp)*(oled_pow(10,f_len)));
  //小数部分
	for(t=0;t<f_len;t++)
	{
		temp=(f_temp/oled_pow(10,f_len-t-1))%10;
		OLED_ShowChar(x+(size2/2)*(t+z_len)+5,y,temp+'0',size2); 
	}
}

void OLED_Refresh_Gram(void)
{
	u8 i,n;
	for(i=0;i<8;i++)
	{
		WriteCmd(0xb0+i); //设置页地址（0~7）
		WriteCmd(0x00); //设置显示位置—列低地址
		WriteCmd(0x10); //设置显示位置—列高地址
		for(n=0;n<128;n++)WriteDat(OLED_GRAM[n][i]);
	}
}
void OLED_DrawPoint(uint8_t x,uint8_t y,uint8_t t)
{
	uint8_t pos,bx,temp=0;
	if(x>127||y>63)return;//超出范围了.
	pos=7-y/8;
	bx=y%8;
	temp=1<<(7-bx);
	if(t)OLED_GRAM[x][pos]|=temp;
	else OLED_GRAM[x][pos]&=~temp;
}
void OLED_DrawLine(unsigned int x1, unsigned int y1, unsigned int x2,unsigned int y2)
{
	unsigned int t; 
	int xerr=0,yerr=0,delta_x,delta_y,distance; 
	int incx,incy,uRow,uCol; 
	delta_x=x2-x1; //计算坐标增量 
	delta_y=y2-y1; 
	uRow=x1; 
	uCol=y1; 
	if(delta_x>0)incx=1; //设置单步方向 
	else if(delta_x==0)incx=0;//垂直线 
	else {incx=-1;delta_x=-delta_x;} 
	if(delta_y>0)incy=1; 
	else if(delta_y==0)incy=0;//水平线 
	else{incy=-1;delta_y=-delta_y;} 
	if( delta_x>delta_y)distance=delta_x; //选取基本增量坐标轴 
	else distance=delta_y; 
	for(t=0;t<=distance+1;t++ )//画线输出 
	{  
		OLED_DrawPoint(uRow,uCol,1);//画点 
		xerr+=delta_x ; 
		yerr+=delta_y ; 
		if(xerr>distance) 
		{ 
			xerr-=distance; 
			uRow+=incx; 
		} 
		if(yerr>distance) 
		{ 
			yerr-=distance; 
			uCol+=incy; 
		} 
	}  
}    

