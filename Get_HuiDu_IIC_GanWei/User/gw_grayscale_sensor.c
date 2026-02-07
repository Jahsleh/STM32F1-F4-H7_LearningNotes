#include "gw_grayscale_sensor.h"
#include "i2c.h"
#define GW_GRAY_ADDR GW_GRAY_ADDR_DEF

uint8_t recv_value = 0,Sensor_Value[8];
void HuiDu_init(void)
{
	volatile int ret_transmit, ret_receive;
	uint8_t i2c_cmd;
		
	i2c_cmd = GW_GRAY_DIGITAL_MODE;
//	ret_transmit = HAL_I2C_Master_Transmit(&hi2c1, GW_GRAY_ADDR << 1, &i2c_cmd, 1, 100);			
//	while(ret_transmit != HAL_OK) 
//	{
//		ret_transmit = HAL_I2C_Master_Transmit(&hi2c1, GW_GRAY_ADDR << 1, &i2c_cmd, 1, 100);		
//		HAL_I2C_DeInit(&hi2c1);
//		MX_I2C1_Init();
//	}	
}

void Get_HuiDu(void)
{
	HAL_I2C_Master_Receive(&hi2c1, GW_GRAY_ADDR << 1, &recv_value, 1, 100);
	SEP_ALL_BIT8(recv_value,Sensor_Value[0],Sensor_Value[1],Sensor_Value[2],Sensor_Value[3],Sensor_Value[4],Sensor_Value[5],Sensor_Value[6],Sensor_Value[7]);
}
