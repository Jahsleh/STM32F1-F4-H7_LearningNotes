#include "Task_Planning.h"
#include "Commu_Location.h"
#include "stdint.h"

Target_Locate Send;
Action_Xulie Target_Position;
void Action_Xulie_init(void)
{
	Target_Position.x[0] = 10;
	Target_Position.y[0] = 0;
	Target_Position.z[0] = 5;	
	Target_Position.x[1] = 0;
	Target_Position.y[1] = 0;
	Target_Position.z[1] = 0;	
	Target_Position.x[2] = 1;
	Target_Position.y[2] = 1;
	Target_Position.z[2] = 1;	
	Target_Position.x[3] = 0;
	Target_Position.y[3] = 0;
	Target_Position.z[3] = 0;	
	Target_Position.x[4] = -1;
	Target_Position.y[4] = -1;
	Target_Position.z[4] = -1;
}
uint8_t Pos_OK = 0;
void ARM_Grab_YuanLiaoQu(void)
{
	int i = 0;
	while(i < 5)
	{
		if(Pos_OK == 1)
		{
			Pos_OK = 0;
			i++;
		}
		Send.X = Target_Position.x[i];
		Send.Y = Target_Position.y[i];
		Send.Z = Target_Position.z[i];
		Send_Cordinat(&Send);
	}
}
