#include "CeJu_TOF400F.h"
#include "usart.h"
#include "stdio.h"

uint8_t CMD_1[8]={0x01,0x03,0x00,0x10,0x00,0x01,0x85,0xcf};
uint8_t CMD_2[8]={0x02,0x03,0x00,0x10,0x00,0x01,0x85,0xfc};//02 03 00 10 00 01 85 FC
uint8_t CMD_3[8]={0x03,0x03,0x00,0x10,0x00,0x01,0x84,0x2d};//03 03 00 10 00 01 84 2D
uint16_t Time;
uint8_t ucRxFinish=0;
uint8_t ucCnt=0,ucLen=0;
uint8_t ucRxData[100];

uint16_t ModbusCRC(uint8_t *ptr,uint16_t ucLen)//CRC校验
{
	uint16_t j,crc=0xffff;
	for(int n=0;n<ucLen;n++)
	{
		crc=ptr[n]^crc;
		for(int i=0;i<8;i++){
			if(crc&0x01)
			{
				crc=crc>>1;
				crc=crc^0xa001;
			}
			else
			{
				crc=crc>>1;
			}
		}
	}

	j=crc>>8;
	j=j|(crc<<8);
	return j;

}


void Delay(void)
{
	unsigned int i=0;
	while(++i<1000);
}
void GetInfrareData(void){
	unsigned int uiData;
	HAL_UART_Transmit(&huart4,CMD_3,8,0xff);
}