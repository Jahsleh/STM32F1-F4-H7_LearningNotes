#include "A1_motor.h"
#include <errno.h>  
#include "usart.h"
#include "string.h"
#include <stdint.h>

__align(1) Motor_Data_Send A1_Motor;

#define PI 3.14153
uint32_t crc32_core(uint32_t* ptr, uint32_t len)
{
	uint32_t xbit = 0;
	uint32_t data = 0;
	uint32_t CRC32 = 0xFFFFFFFF;
	const uint32_t dwPolynomial = 0x04c11db7;
	for (uint32_t i = 0; i < len; i++)
	{
			xbit = (uint32_t)1 << 31;
			data = ptr[i];
			for (uint32_t bits = 0; bits < 32; bits++)
			{
					if (CRC32 & 0x80000000)
					{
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
/*
电机数据包初始化函数和发送函数
*/
uint8_t A1_buffer[34];
void A1_motor_init_Mine(Motor_Data_Send* motor_s)
{
	motor_s->head_data.start[0] = 0xFE;
	motor_s->head_data.start[1] = 0xEE;
	motor_s->head_data.motor_Id = 1;
	motor_s->head_data.reserved = 0;
	
	motor_s->master_data.motor_mode = 10;
	motor_s->master_data.modify_bit = 0xFF;
	motor_s->master_data.read_bit = 0;
	motor_s->master_data.reserved = 0;
	
	motor_s->master_data.modify = 0;
	
	motor_s->master_data.T = 0*256;
	motor_s->master_data.W = 0*128;
	
	motor_s->master_data.Pos = (int)(((2.3*9.1)/6.2832)*16384.0);
	
	motor_s->master_data.K_p = 0.2*2048;
	motor_s->master_data.K_w = 3.0*512;
	
	motor_s->master_data.low_HZ_index = 0;
	motor_s->master_data.low_HZ_byte = 0;
	
	motor_s->master_data.Res = 0;
}
void A1_send_demo_Mine(Motor_Data_Send* motor_s)
{
	uint32_t crc_data;
	A1_motor_init_Mine(motor_s);
	memcpy(A1_buffer,motor_s,30);
	crc_data = crc32_core((uint32_t*)motor_s,7);
	memcpy(A1_buffer+30,&crc_data,4);
	HAL_UART_Transmit_DMA(&huart1,A1_buffer,34);
}
