#include "myus.h"
#include "stdint.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"
int i=0;
int t=0;
uint8_t data[11];
extern int rx_count;
extern int rx_count2;
uint8_t str[22];
uint8_t str2[1];
uint8_t fina_data1[5];
uint8_t proces_data;
lider lider_data;
int x;
uint8_t Pdata;

 void laser1_get()  //获取广播后的测距数据
{
	i=0;
	//80 06 07 73  
	Pdata = 0x50;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0x06;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0x02;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0xA8;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);

}

void data_handle()
{
	//laser1数据处理
	fina_data1[0]=(data[4]-48)*1000;//十位数
	fina_data1[1]=(data[5]-48)*1000;//个位数
	//data[6]是小数点.
	fina_data1[2]=(data[7]-48)*100;//小数点后一位
	fina_data1[3]=(data[8]-48)*10;//小数点后两位
	fina_data1[4]=data[9]-48;//小数点后三位
	lider_data.Lider_Data = fina_data1[0]/1000.0 + fina_data1[1]/1000.0 + fina_data1[2]/1000.0 + fina_data1[3]/1000.0 + fina_data1[4]/10000.0;
	proces_data = fina_data1[0] + fina_data1[1] + fina_data1[2] + fina_data1[3] + fina_data1[4];
//	printf("%f\n",Lider_Data);
//	for(int i = 0;i<5;i++)
//	{
//		printf("%d\n",fina_data1[i]-48);
//	}
	for(x=0;x<5;x++)
	{
		fina_data1[x]=0;
	}
		
}
uint8_t aRxBuffer,bRxBuffer,cRxBuffer;
//中断回调函数
#define USART_REC_LEN  			200  	//定义最大接收字节数 200
uint16_t USART_RX_STA = 0;       //接收状态标记
uint8_t USART_RX_BUF[USART_REC_LEN];     //接收缓冲,最大USART_REC_LEN个字节.

Microphon_Data Micro_RX;
int zhentou = 0,zhenwei = 0;
int buf_i = 0,buf_i2 = 0;

uint8_t Res = 0,Count = 0,check_get = 0;
Usart2_RX Micro2_buf;
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
/* Prevent unused argument(s) compilation warning */
UNUSED(huart);
/* NOTE: This function Should not be modified, when the callback is needed,
the HAL_UART_TxCpltCallback could be implemented in the user file
*/
	if(huart == &huart1)
	{
//		str[i] = aRxBuffer;
//		i++;
//		if(i==11)
//		{
//			i=0;				
//			for(t=0;t<12;t++)
//			{
//				data[t]=str[t];
//				str[t]=0;			
//			}	
//			data_handle();
//		}		
	if(aRxBuffer == 0x0D)
	{
		zhentou = 1;
		buf_i = 0;
		memset(Micro_RX.Usart1_Rx,0,3);
	}
	else if(aRxBuffer == 0x0A)
	{
		zhentou = 0;
		buf_i = 0;
		if(Micro_RX.Usart1_Rx[0] == 48)
		{
			Micro_RX.Micro_Angle = 0;
		}
		else if(Micro_RX.Usart1_Rx[0] == 0x2D)
		{
			if(Micro_RX.Usart1_Rx[1] == 56) Micro_RX.Micro_Angle = -8;
			else if(Micro_RX.Usart1_Rx[1] == 53) 
			{
				if(Micro_RX.Usart1_Rx[2] == 49) Micro_RX.Micro_Angle = -15;
				else if(Micro_RX.Usart1_Rx[2] == 51) Micro_RX.Micro_Angle = -35;
			}
			else if(Micro_RX.Usart1_Rx[1] == 51) Micro_RX.Micro_Angle = -23;
			else if(Micro_RX.Usart1_Rx[1] == 57) Micro_RX.Micro_Angle = -29;
		}
		else if(Micro_RX.Usart1_Rx[0] != 0x2D)
		{
			if(Micro_RX.Usart1_Rx[0] == 56) Micro_RX.Micro_Angle = 8;
			else if(Micro_RX.Usart1_Rx[0] == 53) 
			{
				if(Micro_RX.Usart1_Rx[1] == 49) Micro_RX.Micro_Angle = 15;
				else if(Micro_RX.Usart1_Rx[1] == 51) Micro_RX.Micro_Angle = 35;				
			}
			else if(Micro_RX.Usart1_Rx[0] == 51) Micro_RX.Micro_Angle = 23;
			else if(Micro_RX.Usart1_Rx[0] == 57) Micro_RX.Micro_Angle = 29;
		}
	}
	else if(zhentou == 1)
	{
		Micro_RX.Usart1_Rx[buf_i++] = aRxBuffer;
	}
		Micro_RX.Angle_sum +=  Micro_RX.Micro_Angle;
		buf_i2++;
		if(buf_i2 >= 9)
		{
			Micro_RX.Real_Angle = Micro_RX.Angle_sum / 10;
			buf_i2 = 0;
			Micro_RX.Angle_sum = 0;
		}
		aRxBuffer = 0;
		HAL_UART_Receive_IT(&huart1, (uint8_t *)&aRxBuffer, 1); //开启接收中断		
	}

	
	if(huart == &huart2)
	{
		Res = cRxBuffer;
		if(check_get == 1)
		{
			Micro2_buf.buffer[i] = Res;
			i++;
			if(Res == 'a')
			{
				i=1;
				check_get=0;
			}
			if(i>11)
			{
				i=1;
				check_get=0;
			}
		}
		if(Res == 'a')
		{
			Micro2_buf.buffer[0] = Res;
			check_get = 1;
		}
		if(Micro2_buf.buffer[0] == 'a'&&Micro2_buf.buffer[1] == 'n'&&Micro2_buf.buffer[2] == 'g'&&Micro2_buf.buffer[3] == 'l'&&Micro2_buf.buffer[4] == 'e')
		{
			Micro2_buf.Angle = Micro2_buf.buffer[8]*100+Micro2_buf.buffer[9]*10+Micro2_buf.buffer[10];
		}
	HAL_UART_Receive_IT(&huart2, (uint8_t *)&cRxBuffer, 1); //开启接收中断		
	}
	

	
	
	if(huart == &huart3)
	{
		if((USART_RX_STA&0x8000)==0)//接收未完成
		{
			if(USART_RX_STA&0x4000)//接收到了0x0d
			{
				if(bRxBuffer!=0x0a) memset(USART_RX_BUF,0,200);
				else HAL_UART_Receive_IT(&huart3, (uint8_t *)&bRxBuffer, 1); //开启接收中断	
			}
			else //还没收到0X0D
			{	
				if(bRxBuffer==0x0d)USART_RX_STA|=0x4000;
				else
				{
					USART_RX_BUF[USART_RX_STA&0X3FFF] = bRxBuffer ;
					USART_RX_STA++;
					if(USART_RX_STA>(USART_REC_LEN-1))USART_RX_STA=0;//接收数据错误,重新开始接收	  
				}		 
			}  	
		}
	HAL_UART_Receive_IT(&huart3, (uint8_t *)&bRxBuffer, 1); //开启接收中断	
	}
}
