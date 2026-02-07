#include<stdio.h>
#include"stdint.h"
#include"usart.h"

//#define BYTE0(dwTemp)       (*(char *)(&dwTemp))
//#define BYTE1(dwTemp)       (*((char *)(&dwTemp) + 1))
//#define BYTE2(dwTemp)       (*((char *)&(dwTemp) + 2))
//#define BYTE3(dwTemp)       (*((char *)(&dwTemp) + 3))

//extern unsigned char DateToSend[100];
//void ANODT_SendF1(int16_t angle_x,int16_t angle_y,int16_t angle_z);
void sent_data(int16_t A,int16_t B,int16_t C,unsigned char _fu);
