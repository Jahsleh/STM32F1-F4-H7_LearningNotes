/*
 * GetData.c
 *
 *  Created on: Mar 17, 2023
 *      Author: 25477
 */
#include "stdint.h"
#include "GetData.h"
#include "usart.h"
extern uint8_t Buff[100];
uint8_t ACC[PRO_SIZE];
uint8_t ANGLE[PRO_SIZE];
uint8_t ANGVEL[PRO_SIZE];
uint8_t MAG[PRO_SIZE];
int i = 0,j=0,k=0;
char ACC_CHECK,ANGLE_CHECK,ANGVEL_CHECK,MAG_CHECK;

void DataChange(uint8_t *Buff){
	for(i=0;i<100;i++){
		if(Buff[i] == 0x55 && Buff[i+1] == 0x51){
			for(j=0,k=i;j<PRO_SIZE;j++,k++){
				ACC[j] = Buff[k];
				ANGVEL[j] = Buff[PRO_SIZE+k];
				ANGLE[j] = Buff[PRO_SIZE*2+k];
				MAG[j] = Buff[PRO_SIZE*3+k];
			}
			break;
		}

	}

	if(ACC[0] == 0x55 && ANGLE[0] == 0x55 && ANGVEL[0] == 0x55 && MAG[0] == 0x55){
		ACC_CHECK = ACC[0]+ACC[1]+ACC[2]+ACC[3]+ACC[4]+ACC[5]+ACC[6]+ACC[7]+ACC[8]+ACC[9];
		ANGLE_CHECK = ANGLE[0]+ANGLE[1]+ANGLE[2]+ANGLE[3]+ANGLE[4]+ANGLE[5]+ANGLE[6]+ANGLE[7]+ANGLE[8]+ANGLE[9];
		ANGVEL_CHECK = ANGVEL[0]+ANGVEL[1]+ANGVEL[2]+ANGVEL[3]+ANGVEL[4]+ANGVEL[5]+ANGVEL[6]+ANGVEL[7]+ANGVEL[8]+ANGVEL[9];
		MAG_CHECK = MAG[0]+MAG[1]+MAG[2]+MAG[3]+MAG[4]+MAG[5]+MAG[6]+MAG[7]+MAG[8]+MAG[9];
		if(ACC[1] == 0x51 && ACC[10] == ACC_CHECK){
			acc1.X_acc = (float)((short)((short)ACC[3]<<8|ACC[2]))/32768.0*16*9.8;
			acc1.Y_acc = (float)((short)((short)ACC[5]<<8|ACC[4]))/32768.0*16*9.8;
			acc1.Z_acc = (float)((short)((short)ACC[7]<<8|ACC[6]))/32768.0*16*9.8;
			acc1.tem = (float)((short)((short)ACC[9]<<8|ACC[8]))/100.0;
		}
		if(ANGVEL[1] == 0x52 && ANGVEL[10] == ANGVEL_CHECK){
			angvel1.X_angvel = (float)((short)((short)ANGVEL[3]<<8|ANGVEL[2]))/32768.0*2000;
			angvel1.Y_angvel = (float)((short)((short)ANGVEL[5]<<8|ANGVEL[4]))/32768.0*2000;
			angvel1.Z_angvel = (float)((short)((short)ANGVEL[7]<<8|ANGVEL[6]))/32768.0*2000;
			angvel1.tem = (float)((short)((short)ANGVEL[9]<<8|ANGVEL[8]))/100.0;
		}
		if(ANGLE[1] == 0x53 && ANGLE[10] == ANGLE_CHECK){
			ang1.X_angle = (float)((short)((short)ANGLE[3]<<8|ANGLE[2]))/32768.0*180;
			ang1.Y_angle = (float)((short)((short)ANGLE[5]<<8|ANGLE[4]))/32768.0*180;
			ang1.Z_angle = (float)((short)((short)ANGLE[7]<<8|ANGLE[6]))/32768.0*180;
			ang1.tem = (float)((short)((short)ANGLE[9]<<8|ANGLE[8]));
		}
		if(MAG[1] == 0x54 && MAG[10] == MAG_CHECK){
			mag1.X_mag = (float)(short)((short)MAG[3]<<8|MAG[2]);
			mag1.Y_mag = (float)(short)((short)MAG[5]<<8|MAG[4]);
			mag1.Z_mag = (float)(short)((short)MAG[7]<<8|MAG[6]);
			mag1.tem = (float)((short)((short)MAG[9]<<8|MAG[8]))/100.0;
		}
	}
}




