#ifndef __US_H
#define __US_H

#include "stdint.h"

typedef struct
{
	float Lider_Data;
	uint32_t lider_data_z;
}lider;

void laser1_get(void );
void data_handle(void );
 
#endif

