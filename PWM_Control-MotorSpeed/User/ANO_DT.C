#include"ANO_DT.h"
//unsigned char DateToSend[100];

//void ANODT_SendF1(int16_t angle_x,int16_t angle_y,int16_t angle_z)
//{
//	unsigned char cnt = 0;
//	
//	DateToSend[cnt++] = 0xAA;
//	DateToSend[cnt++] = 0xFF;
//	DateToSend[cnt++] = 0xF1;
//	DateToSend[cnt++] = 8;
//	
//	DateToSend[cnt++] = BYTE0(angle_x);
//	DateToSend[cnt++] = BYTE1(angle_x);
//	
//	DateToSend[cnt++] = BYTE0(angle_y);
//	DateToSend[cnt++] = BYTE1(angle_y);	
//	
//	DateToSend[cnt++] = BYTE0(angle_z);
//	DateToSend[cnt++] = BYTE1(angle_z);
//
//	unsigned char sc = 0;
//	unsigned char ac = 0;
//	for(uint8_t i = 0;i<DateToSend[3]+4;i++)
//	{
//		sc += DateToSend[i];
//		ac += sc;
//	}
//	
//	DateToSend[cnt++] = sc;
//	DateToSend[cnt++] = ac;
//	
//	for(int i = 0;i < cnt;i++)HAL_UART_Transmit(&huart1, &DateToSend[i], 1,0xFFFF); //将DateToSend里的数据发送出去
//}
/**********为了匿名四轴上位机的协议定义的变量****************************/
//cup为小端模式存储，也就是在存储的时候，低位被存在0字节，高位在1字节
#define BYTE0(dwTemp)       (*(char *)(&dwTemp))	 //取出int型变量的低字节
#define BYTE1(dwTemp)       (*((char *)(&dwTemp) + 1))	 //	取存储在此变量下一内存字节的内容，高字节
#define BYTE2(dwTemp)       (*((char *)(&dwTemp) + 2))
#define BYTE3(dwTemp)       (*((char *)(&dwTemp) + 3))


unsigned char BUFF[30];

void sent_data(int16_t A,int16_t B,int16_t C,unsigned char _fu)
{
	int i;
	unsigned char sumcheck = 0;
	unsigned char addcheck = 0;
	unsigned char _cnt=0;
	BUFF[_cnt++]=0xAA;//帧头
	BUFF[_cnt++]=0xFF;//目标地址
	BUFF[_cnt++]=0X03;//功能码
	BUFF[_cnt++]=7;//数据长度
	BUFF[_cnt++]=BYTE0(A);//数据内容,小段模式，低位在前
	BUFF[_cnt++]=BYTE1(A);//需要将字节进行拆分，调用上面的宏定义即可。
	BUFF[_cnt++]=BYTE0(B);
	BUFF[_cnt++]=BYTE1(B);	
	BUFF[_cnt++]=BYTE0(C);
	BUFF[_cnt++]=BYTE1(C);

	BUFF[_cnt++]=BYTE1(_fu);
	//SC和AC的校验直接抄最上面上面简介的即可
	for(i=0;i<BUFF[3]+4;i++) 
	{
		sumcheck+=BUFF[i];
		addcheck+=sumcheck;
	}
	BUFF[_cnt++]=sumcheck;	
	BUFF[_cnt++]=addcheck;	
	
	for(i=0;i<_cnt;i++) HAL_UART_Transmit(&huart1, &BUFF[i], 1,0xFFFF); //将DateToSend里的数据发送出去
}
