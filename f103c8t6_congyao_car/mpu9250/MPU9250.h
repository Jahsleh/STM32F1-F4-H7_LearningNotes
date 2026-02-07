/*
 * MPU925.h
 *
 *  Created on: 23 ìàÿ 2018 ã.
 *      Author: Max
 */

#ifndef MPU925_H_
#define MPU925_H_

#include "main.h"
#include "MPU9250_Config.h"
#include <stdbool.h>

#define Acc_Gain 0.0004883f //¼ÓËÙ¶È±ä³ÉG (³õÊ¼»¯¼ÓËÙ¶ÈÁ¿³Ì¡À16g LSBa = 2*16/65535.0)
#define Gyro_Gain 0.0609756f //½ÇËÙ¶È±ä³É¶È (³õÊ¼»¯ÍÓÂÝÒÇÂúÁ¿³Ì¡À2000 LSBg = 2*2000/65535.0)
#define Gyro_Gr 0.0010641f //½ÇËÙ¶È±ä³É»¡¶È(3.1415/180 * LSBg)
#define G 9.80665f // m/s^2   //ÖØÁ¦³£Êý
#define RAD_TO_ANGLE 57.2957795f    //»¡¶È×ª»»µ½½Ç¶ÈµÄ¹«Ê½£º1»¡¶È = 180/PI
#define Meg_Gain 0.006f

#define K1 0.1f    //»¥²¹ÂË²¨È¨Êý£¨³£Êì£©
#define	T1 0.0014012f    //»ý·ÖÊ±¼ä³£Êý
#define K_L_FILTER  0.035f   //µÍÍ¨ÂË²¨³£Êì£¬Ô½Ð¡Ð§¹ûÔ½ºÃ£¬µ«ÊÇÖÍºóÒ²¸üÑÏÖØ

#define offset_app_0  0.9859074f   //ÍÖÇòÄâºÏËã·¨ÓÃµÄ³£Á¿
#define offset_app_1  0.0386250f
#define offset_app_2  -0.0227332f
#define offset_app_3  1.0839632f
#define offset_app_4  0.0634173f
#define offset_app_5  0.9413802f

#define MagOffset_x  0.7936247f   //´ÅÁ¦¼ÆÁãÆ®£¨Ò²ÊÇÓÃÈí¼þËã³öÀ´µÄ
#define MagOffset_y  1.2913141f
#define MagOffset_z  0.7158783f

typedef enum GyroRange_ {
	GYRO_RANGE_250DPS = 0,
	GYRO_RANGE_500DPS,
	GYRO_RANGE_1000DPS,
	GYRO_RANGE_2000DPS,
} GyroRange;

typedef enum AccelRange_ {
	ACCEL_RANGE_2G = 0,
	ACCEL_RANGE_4G,
	ACCEL_RANGE_8G,
	ACCEL_RANGE_16G,
} AccelRange;

typedef enum DLPFBandwidth_ {
	DLPF_BANDWIDTH_184HZ = 0,
	DLPF_BANDWIDTH_92HZ,
	DLPF_BANDWIDTH_41HZ,
	DLPF_BANDWIDTH_20HZ,
	DLPF_BANDWIDTH_10HZ,
	DLPF_BANDWIDTH_5HZ,
} DLPFBandwidth;

typedef enum SampleRateDivider_ {
	LP_ACCEL_ODR_0_24HZ = 0,
	LP_ACCEL_ODR_0_49HZ,
	LP_ACCEL_ODR_0_98HZ,
	LP_ACCEL_ODR_1_95HZ,
	LP_ACCEL_ODR_3_91HZ,
	LP_ACCEL_ODR_7_81HZ,
	LP_ACCEL_ODR_15_63HZ,
	LP_ACCEL_ODR_31_25HZ,
	LP_ACCEL_ODR_62_50HZ,
	LP_ACCEL_ODR_125HZ,
	LP_ACCEL_ODR_250HZ,
	LP_ACCEL_ODR_500HZ,
} SampleRateDivider;


uint8_t MPU9250_Init(void);
/* read the data, each argiment should point to a array for x, y, and x */
void MPU9250_GetData(int16_t* AccData, int16_t* MagData, int16_t* GyroData);

/* sets the sample rate divider to values other than default */
void MPU9250_SetSampleRateDivider(SampleRateDivider srd);
/* sets the DLPF bandwidth to values other than default */
void MPU9250_SetDLPFBandwidth(DLPFBandwidth bandwidth);
/* sets the gyro full scale range to values other than default */
void MPU9250_SetGyroRange(GyroRange range);
/* sets the accelerometer full scale range to values other than default */
void MPU9250_SetAccelRange(AccelRange range);


void OffSet_Date(MPU9250_Date* offset_acc,MPU9250_Date* offset_gyro,MPU9250_Date* offset_meg,MPU9250_Date* getdate);
void Low_Filter(MPU9250_Date* getdate);
#endif /* MPU925_H_ */





