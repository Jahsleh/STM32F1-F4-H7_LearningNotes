#include "myus.h"
#include "stdint.h"
#include "usart.h"
#include "stdio.h"
#include "string.h"

uint8_t data[11];
uint8_t fina_data1[5];
lider lider_data;

/*******************************************************************
功 能：ASCII转十进制
输 入：ASCII字符（参数范围'0'到'9'（即0x30到0x39））
返 回：十进制数
示 例：输入ASCII字符参数'5'和'9'（即0x35和0x39）,返回十进制数59
********************************************************************/
uint8_t ACSII_To_DEC(uint8_t ascii_)
{
	uint16_t DEC;
	
	if((ascii_ >= '0')&&(ascii_ <= '9'))//将字符转化成相应的数字
		ascii_ -= '0';

	DEC = ascii_;
	
	return DEC;
}

void laser1_get()  //获取广播后的测距数据
{
	uint8_t Pdata;
	//单次80 06 02 78
	//连续80 06 03 77
	Pdata = 0x80;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0x06;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0x02;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);
	Pdata = 0x78;
	HAL_UART_Transmit(&huart1,&Pdata,1,0xff);
	HAL_Delay(2);

}

void data_handle()
{
	fina_data1[0]=ACSII_To_DEC(data[4]);//十位数
	fina_data1[1]=ACSII_To_DEC(data[5]);//个位数
	//data[6]是小数点.
	fina_data1[2]=ACSII_To_DEC(data[7]);//小数点后一位
	fina_data1[3]=ACSII_To_DEC(data[8]);//小数点后两位
	fina_data1[4]=ACSII_To_DEC(data[9]);//小数点后三位
	lider_data.Lider_Data = fina_data1[0] + fina_data1[1] + fina_data1[2]/10.0 + fina_data1[3]/100.0 + fina_data1[4]/1000.0;
	lider_data.lider_data_z = fina_data1[0] + fina_data1[1] + fina_data1[2] + fina_data1[3] + fina_data1[4];
}
