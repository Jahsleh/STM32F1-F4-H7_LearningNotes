#include "Commu_Location.h"
#include "stdint.h"
#include "string.h"
#include "spi.h"
#include "Robot_ARM_Control.h"

uint8_t BanYun_ShunXu[6] = {0};

extern ARM_Joint Robotic_Arm_Param;
uint8_t SPI_Test[14] = {0};
uint8_t Arm_x[4],Arm_y[4],Arm_z[4];

void Send_Cordinat(Target_Locate* Target)
{
	memcpy(Arm_x,&Target->X,4);
	memcpy(Arm_y,&Target->Y,4);
	memcpy(Arm_z,&Target->Z,4);
	SPI_Test[0] = 0xaa,SPI_Test[1] = Arm_x[0],SPI_Test[2] = Arm_x[1],SPI_Test[3] = Arm_x[2],\
	SPI_Test[4] = Arm_x[3],SPI_Test[5] = Arm_y[0],SPI_Test[6] = Arm_y[1],SPI_Test[7] = Arm_y[2],\
	SPI_Test[8] = Arm_y[3],SPI_Test[9] = Arm_z[0],SPI_Test[10] = Arm_z[1],SPI_Test[11] = Arm_z[2],\
	SPI_Test[12] = Arm_z[3],SPI_Test[13] = 0xbb;

	HAL_SPI_Transmit(&hspi1,SPI_Test,sizeof(SPI_Test),0xff);
}
