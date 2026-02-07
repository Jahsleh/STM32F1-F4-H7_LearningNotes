#ifndef _CAR_CONTROL_H
#define _CAR_CONTROL_H
#include "stm32f1xx_hal.h"

#define left_near_number 1
#define right_near_number 2

void System_init(void);
void wait_zhuanghuo(void);
void wait_xiehuo(void);
void to_turn_to(int diretion);
void Motor_stop(void);
void go_to_Phamacy(int* number);
void resive_number_waite(void);
void go_to_Phamacy(int* number);


#endif
