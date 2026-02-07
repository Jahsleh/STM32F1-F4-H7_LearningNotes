#ifndef __PWM_SPEED_H
#define __PWM_SPEED_H

#include"stdint.h"

extern short  encoder_right,encoder_left,direction_right,direction_left;
extern double speed_right,speed_left;

void delay_ms(uint16_t delay_ms);

#endif
