#include "A1_motor.h"
#include "stdint.h"
#include <errno.h>  
#include "usart.h"
#include "string.h"


#define PI 3.14153
uint32_t crc32_core(uint32_t* ptr, uint32_t len){
uint32_t xbit = 0;
uint32_t data = 0;
uint32_t CRC32 = 0xFFFFFFFF;
const uint32_t dwPolynomial = 0x04c11db7;
for (uint32_t i = 0; i < len; i++){
xbit = 1 << 31;
data = ptr[i];
for (uint32_t bits = 0; bits < 32; bits++){
if (CRC32 & 0x80000000){
CRC32 <<= 1;
CRC32 ^= dwPolynomial;
}
else
CRC32 <<= 1;
if (data & xbit)
CRC32 ^= dwPolynomial;
xbit >>= 1;
}
}
return CRC32;
}

uint8_t A1_buffer[50];
uint32_t A1_crc[7];
MOTOR_send motor_t0,motor_t1,motor_t2,motor_t3;

int16_t ddd;
	
void A1_send_demo()
{
	//Cal_fps.AK10_1_fps++;
	static uint64_t paixu;
	static uint32_t temp;	
	paixu ++;
	//paixu = 1;
//	motor_t0.motor_send_data.Mdata.T = ak10_motor_1.out_current * 256;
//	motor_t1.motor_send_data.Mdata.T = ak10_motor_2.out_current * 256;
//	motor_t2.motor_send_data.Mdata.T = ak10_motor_3.out_current * 256;
//	motor_t3.motor_send_data.Mdata.T = ak10_motor_4.out_current * 256;
//	motor_t0.motor_send_data.Mdata.T = 0;
//	motor_t1.motor_send_data.Mdata.T = 0;
//	motor_t2.motor_send_data.Mdata.T = 0;
//	motor_t3.motor_send_data.Mdata.T = 0;
//	motor_t0.motor_send_data.Mdata.T = 25;
//	motor_t1.motor_send_data.Mdata.T = 25;
	if(paixu%2 == 0)	
	{
		memcpy(A1_buffer,&motor_t0.motor_send_data,30);
		temp = crc32_core((uint32_t *)A1_buffer,7);
	  memcpy(A1_buffer+30,&temp,4);
		HAL_UART_Transmit_DMA(&huart1,A1_buffer,34);	
	}
		if(paixu%2 == 1)	
	{
		memcpy(A1_buffer,&motor_t1.motor_send_data,30);
		temp = crc32_core((uint32_t *)A1_buffer,7);
	  memcpy(A1_buffer+30,&temp,4);
		HAL_UART_Transmit_DMA(&huart1,A1_buffer,34);	
	}
//		if(paixu%4 == 2)	
//	{
//		memcpy(A1_buffer,&motor_t2.motor_send_data,30);
//		temp = crc32_core((uint32_t *)A1_buffer,7);
//	  memcpy(A1_buffer+30,&temp,4);
//		//HAL_UART_Transmit_DMA(&huart6,A1_buffer,34);	
//	}
//		if(paixu%4 == 3)	
//	{
//		memcpy(A1_buffer,&motor_t3.motor_send_data,30);
//		temp = crc32_core((uint32_t *)A1_buffer,7);
//	  memcpy(A1_buffer+30,&temp,4);
//		//HAL_UART_Transmit_DMA(&huart6,A1_buffer,34);	
//	}
	
}
void A1_motor_init()
{
	motor_t0.id = 0;
	motor_t0.motor_send_data.head.start[0] = 0xFE;
	motor_t0.motor_send_data.head.start[1] = 0xEE;
	motor_t0.motor_send_data.head.motorID = 0;
	motor_t0.motor_send_data.Mdata.mode = 10;
	motor_t0.motor_send_data.Mdata.ModifyBit = 0xFF;

	motor_t1.id = 1;
	motor_t1.motor_send_data.head.start[0] = 0xFE;
	motor_t1.motor_send_data.head.start[1] = 0xEE;
	motor_t1.motor_send_data.head.motorID = 1;
	motor_t1.motor_send_data.Mdata.mode = 10;
	motor_t1.motor_send_data.Mdata.ModifyBit = 0xFF;
	
	motor_t2.id = 0;
	motor_t2.motor_send_data.head.start[0] = 0xFE;
	motor_t2.motor_send_data.head.start[1] = 0xEE;
	motor_t2.motor_send_data.head.motorID = 0;
	motor_t2.motor_send_data.Mdata.mode = 10;
	motor_t2.motor_send_data.Mdata.ModifyBit = 0xFF;
	
	motor_t3.id = 1;
	motor_t3.motor_send_data.head.start[0] = 0xFE;
	motor_t3.motor_send_data.head.start[1] = 0xEE;
	motor_t3.motor_send_data.head.motorID = 1;
	motor_t3.motor_send_data.Mdata.mode = 10;
	motor_t3.motor_send_data.Mdata.ModifyBit = 0xFF;
}
