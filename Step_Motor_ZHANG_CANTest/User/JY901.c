#include "stdint.h"
#include "usart.h"

//void StartSetAcc(){

//						uint8_t ucBuff[8];
//	          ucBuff[0] = 0xFF;
//            ucBuff[1] = 0xAA;
//            ucBuff[2] = 0x01 & 0xFF;
//            ucBuff[3] = 0x01 & 0xff;
//            ucBuff[4] = 0x01 >> 8;
//						int flag  = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
////						printf("flagStart:%d\n",flag);
//}
//void UnlockAcc(){
//						uint8_t ucBuff[8];
//	          ucBuff[0] = 0xFF;
//            ucBuff[1] = 0xAA;
//            ucBuff[2] = 0x69 & 0xFF;
//            ucBuff[3] = 0xB588 & 0xff;
//            ucBuff[4] = 0xB588 >> 8;
//						int flag  = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
////						printf("flagUnlock:%d\n",flag);
//}
//void StopSetAcc(){
//						uint8_t ucBuff[8];
//	          ucBuff[0] = 0xFF;
//            ucBuff[1] = 0xAA;
//            ucBuff[2] = 0x00 & 0xFF;
//            ucBuff[3] = 0x00 & 0xff;
//            ucBuff[4] = 0x00 >> 8;
//						int flag = HAL_UART_Transmit(&huart1,ucBuff,5,0xff);
////						printf("flagStop:%d\n",flag);
//}
