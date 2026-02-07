#ifndef LADER_CONTROL_H
#define LADER_CONTROL_H

#include"main.h"

typedef struct
{
	uint8_t Stop;
	uint8_t Slow1,Slow2,Slow3;
}Master_Command;

void celiang_Start_dan(void);
void celiang_Start_duo(void);
void Lader_Stop(void);
void Lader_Go(uint8_t Speed);
void Lader_Celiang_Zhouqi(uint8_t Speed);
uint8_t KEY_Scan(uint8_t mode);

#endif
