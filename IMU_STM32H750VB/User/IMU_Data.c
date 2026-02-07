#include"IMU_Data.h"
#include"fdcan.h"

uint8_t FDCAN_RX_nine[10][8];
uint8_t FDCAN_RX_IMU[64];
uint8_t FDCAN_RX_AHRS[56];
int imutype = 0;
int ahrstype = 0;

IMU_Data_Pakage IMU_paket;
AHRS_Data_Pakage AHRS_paket;
FDCAN_TxHeaderTypeDef IMU_TX_Header;

/************************************************************************
CRC8校验
************************************************************************/
static const uint8_t CRC8Table[] = {
	0, 94, 188, 226, 97, 63, 221, 131, 194, 156, 126, 32, 163, 253, 31, 65, 
	157, 195,33, 127, 252, 162, 64, 30, 95, 1, 227, 189, 62, 96, 130, 220, 
	35, 125, 159, 193, 66, 28, 254, 160, 225, 191, 93, 3, 128, 222, 60, 98, 
	190, 224, 2, 92, 223, 129, 99, 61, 124, 34, 192, 158, 29, 67, 161, 255, 
	70, 24, 250, 164, 39, 121, 155, 197, 132, 218, 56, 102, 229, 187, 89, 7, 
	219, 133, 103, 57, 186, 228, 6, 88, 25, 71, 165, 251, 120, 38, 196, 154, 
	101, 59, 217, 135, 4, 90, 184, 230, 167, 249, 27, 69, 198, 152, 122, 36, 
	248, 166, 68, 26, 153, 199, 37, 123, 58, 100, 134, 216, 91, 5, 231, 185, 
	140, 210, 48, 110, 237, 179, 81, 15, 78, 16, 242, 172, 47, 113, 147, 205, 
	17, 79, 173, 243, 112, 46, 204, 146, 211, 141, 111, 49, 178, 236, 14, 80,
	175, 241, 19, 77, 206, 144, 114, 44, 109, 51, 209, 143, 12, 82, 176, 238, 
	50, 108, 142, 208, 83, 13, 239, 177, 240, 174, 76, 18, 145, 207, 45, 115,
	202, 148, 118, 40, 171, 245, 23, 73, 8, 86, 180, 234, 105, 55, 213, 139, 
	87, 9, 235, 181, 54, 104, 138, 212, 149, 203, 41, 119, 244, 170, 72, 22, 
	233, 183, 85, 11, 136, 214, 52, 106, 43, 117, 151, 201, 74, 20, 246, 168, 
	116, 42, 200, 150, 21, 75, 169, 247, 182, 232, 10, 84, 215, 137, 107, 53
};
uint8_t CRC8_Table(uint8_t* p, uint8_t counter)
{
	uint8_t crc8 = 0;
	for (int i = 0; i < counter; i++)
	{
		uint8_t value = p[i];
		uint8_t new_index = crc8 ^ value;
		crc8 = CRC8Table[new_index];
	}
	return (crc8);
}
/*************************************************************************/
/************************************************************************
CRC16校验
************************************************************************/
static const uint16_t CRC16Table[256] =
{
	0x0000, 0x1021, 0x2042, 0x3063, 0x4084, 0x50A5, 0x60C6, 0x70E7, 
	0x8108, 0x9129, 0xA14A, 0xB16B, 0xC18C, 0xD1AD, 0xE1CE, 0xF1EF, 
	0x1231, 0x0210, 0x3273, 0x2252, 0x52B5, 0x4294, 0x72F7, 0x62D6, 
	0x9339, 0x8318, 0xB37B, 0xA35A, 0xD3BD, 0xC39C, 0xF3FF, 0xE3DE, 
	0x2462, 0x3443, 0x0420, 0x1401, 0x64E6, 0x74C7, 0x44A4, 0x5485, 
	0xA56A, 0xB54B, 0x8528, 0x9509, 0xE5EE, 0xF5CF, 0xC5AC, 0xD58D, 
	0x3653, 0x2672, 0x1611, 0x0630, 0x76D7, 0x66F6, 0x5695, 0x46B4, 
	0xB75B, 0xA77A, 0x9719, 0x8738, 0xF7DF, 0xE7FE, 0xD79D, 0xC7BC, 
	0x48C4, 0x58E5, 0x6886, 0x78A7, 0x0840, 0x1861, 0x2802, 0x3823, 
	0xC9CC, 0xD9ED, 0xE98E, 0xF9AF, 0x8948, 0x9969, 0xA90A, 0xB92B, 
	0x5AF5, 0x4AD4, 0x7AB7, 0x6A96, 0x1A71, 0x0A50, 0x3A33, 0x2A12, 
	0xDBFD, 0xCBDC, 0xFBBF, 0xEB9E, 0x9B79, 0x8B58, 0xBB3B, 0xAB1A,
	0x6CA6, 0x7C87, 0x4CE4, 0x5CC5, 0x2C22, 0x3C03, 0x0C60, 0x1C41, 
	0xEDAE, 0xFD8F, 0xCDEC, 0xDDCD, 0xAD2A, 0xBD0B, 0x8D68, 0x9D49, 
	0x7E97, 0x6EB6, 0x5ED5, 0x4EF4, 0x3E13, 0x2E32, 0x1E51, 0x0E70, 
	0xFF9F, 0xEFBE, 0xDFDD, 0xCFFC, 0xBF1B, 0xAF3A, 0x9F59, 0x8F78, 
	0x9188, 0x81A9, 0xB1CA, 0xA1EB, 0xD10C, 0xC12D, 0xF14E, 0xE16F, 
	0x1080, 0x00A1, 0x30C2, 0x20E3, 0x5004, 0x4025, 0x7046, 0x6067, 
	0x83B9, 0x9398, 0xA3FB, 0xB3DA, 0xC33D, 0xD31C, 0xE37F, 0xF35E, 
	0x02B1, 0x1290, 0x22F3, 0x32D2, 0x4235, 0x5214, 0x6277, 0x7256, 
	0xB5EA, 0xA5CB, 0x95A8, 0x8589, 0xF56E, 0xE54F, 0xD52C, 0xC50D, 
	0x34E2, 0x24C3, 0x14A0, 0x0481, 0x7466, 0x6447, 0x5424, 0x4405, 
	0xA7DB, 0xB7FA, 0x8799, 0x97B8, 0xE75F, 0xF77E, 0xC71D, 0xD73C, 
	0x26D3, 0x36F2, 0x0691, 0x16B0, 0x6657, 0x7676, 0x4615, 0x5634, 
	0xD94C, 0xC96D, 0xF90E, 0xE92F, 0x99C8, 0x89E9, 0xB98A, 0xA9AB, 
	0x5844, 0x4865, 0x7806, 0x6827, 0x18C0, 0x08E1, 0x3882, 0x28A3, 
	0xCB7D, 0xDB5C, 0xEB3F, 0xFB1E, 0x8BF9, 0x9BD8, 0xABBB, 0xBB9A, 
	0x4A75, 0x5A54, 0x6A37, 0x7A16, 0x0AF1, 0x1AD0, 0x2AB3, 0x3A92, 
	0xFD2E, 0xED0F, 0xDD6C, 0xCD4D, 0xBDAA, 0xAD8B, 0x9DE8, 0x8DC9, 
	0x7C26, 0x6C07, 0x5C64, 0x4C45, 0x3CA2, 0x2C83, 0x1CE0, 0x0CC1, 
	0xEF1F, 0xFF3E, 0xCF5D, 0xDF7C, 0xAF9B, 0xBFBA, 0x8FD9, 0x9FF8, 
	0x6E17, 0x7E36, 0x4E55, 0x5E74, 0x2E93, 0x3EB2, 0x0ED1, 0x1EF0
};
uint16_t CRC16_Table(uint8_t* p, uint8_t counter)
{
	uint16_t crc16 = 0;
	for (int i = 0; i < counter; i++)
	{
		uint8_t value = p[i];
		crc16 = CRC16Table[((crc16 >> 8) ^ value) & 0xff] ^ (crc16 << 8);
	}
	return (crc16);
}
/*************************************************************************/
/**************************************************************************
实现16进制的can数据转换成浮点型数据
**************************************************************************/
float DATA_Trans(uint8_t Data_1,uint8_t Data_2,uint8_t Data_3,uint8_t Data_4)
{
  int64_t transition_32;
	float tmp=0;
	int sign=0;
	int exponent=0;
	float mantissa=0;
  transition_32 = 0;
  transition_32 |=  Data_4<<24;   
  transition_32 |=  Data_3<<16; 
	transition_32 |=  Data_2<<8;
	transition_32 |=  Data_1;
  sign = (transition_32 & 0x80000000) ? -1 : 1;//符号位
	//先右移操作，再按位与计算，出来结果是30到23位对应的e
	exponent = ((transition_32 >> 23) & 0xff) - 127;
	//将22~0转化为10进制，得到对应的x系数 
	mantissa = 1 + ((float)(transition_32 & 0x7fffff) / 0x7fffff);
	tmp=sign * mantissa * pow(2, exponent);
	return tmp;
}
long long timestamp(uint8_t Data_1,uint8_t Data_2,uint8_t Data_3,uint8_t Data_4)
{
  uint32_t transition_32;
  transition_32 = 0;
  transition_32 |=  Data_4<<24;   
  transition_32 |=  Data_3<<16; 
	transition_32 |=  Data_2<<8;
	transition_32 |=  Data_1;
	return transition_32;
}
/*************************************************************************/
/**************************************************************************
实现16进制的can数据转换成浮点型数据
**************************************************************************/
uint8_t Can_Hex2Dec(void)
{
	if(ahrstype==1)
	{
		if(FDCAN_RX_AHRS[1]==TYPE_AHRS&&FDCAN_RX_AHRS[2]==AHRS_LEN)
		{		
			AHRS_paket.Roll_Speed=DATA_Trans(FDCAN_RX_AHRS[7],FDCAN_RX_AHRS[8],FDCAN_RX_AHRS[9],FDCAN_RX_AHRS[10]);       //横滚角速度
			AHRS_paket.Pitch_Speed=DATA_Trans(FDCAN_RX_AHRS[11],FDCAN_RX_AHRS[12],FDCAN_RX_AHRS[13],FDCAN_RX_AHRS[14]);   //俯仰角速度
			AHRS_paket.Heading_Speed=DATA_Trans(FDCAN_RX_AHRS[15],FDCAN_RX_AHRS[16],FDCAN_RX_AHRS[17],FDCAN_RX_AHRS[18]); //偏航角速度
				
			AHRS_paket.Roll=DATA_Trans(FDCAN_RX_AHRS[19],FDCAN_RX_AHRS[20],FDCAN_RX_AHRS[21],FDCAN_RX_AHRS[22]);      //横滚角
			AHRS_paket.Pitch=DATA_Trans(FDCAN_RX_AHRS[23],FDCAN_RX_AHRS[24],FDCAN_RX_AHRS[25],FDCAN_RX_AHRS[26]);     //俯仰角
			AHRS_paket.Heading=DATA_Trans(FDCAN_RX_AHRS[27],FDCAN_RX_AHRS[28],FDCAN_RX_AHRS[29],FDCAN_RX_AHRS[30]);	 //偏航角
				
			AHRS_paket.Q1=DATA_Trans(FDCAN_RX_AHRS[31],FDCAN_RX_AHRS[32],FDCAN_RX_AHRS[33],FDCAN_RX_AHRS[34]);  //四元数
			AHRS_paket.Q2=DATA_Trans(FDCAN_RX_AHRS[35],FDCAN_RX_AHRS[36],FDCAN_RX_AHRS[37],FDCAN_RX_AHRS[38]);
			AHRS_paket.Q3=DATA_Trans(FDCAN_RX_AHRS[39],FDCAN_RX_AHRS[40],FDCAN_RX_AHRS[41],FDCAN_RX_AHRS[42]);
			AHRS_paket.Q4=DATA_Trans(FDCAN_RX_AHRS[43],FDCAN_RX_AHRS[44],FDCAN_RX_AHRS[45],FDCAN_RX_AHRS[46]);
			AHRS_paket.Time_Stamp=timestamp(FDCAN_RX_AHRS[47],FDCAN_RX_AHRS[48],FDCAN_RX_AHRS[49],FDCAN_RX_AHRS[50]);   //时间戳
		}
	ahrstype=0;
	}
	if(imutype==1)
	{
		if(FDCAN_RX_IMU[1]==TYPE_IMU&&FDCAN_RX_IMU[2]==IMU_LEN)
		{
			
		IMU_paket.Gyroscope_X=DATA_Trans(FDCAN_RX_IMU[7],FDCAN_RX_IMU[8],FDCAN_RX_IMU[9],FDCAN_RX_IMU[10]);  //角速度
		IMU_paket.Gyroscope_Y=DATA_Trans(FDCAN_RX_IMU[11],FDCAN_RX_IMU[12],FDCAN_RX_IMU[13],FDCAN_RX_IMU[14]);
		IMU_paket.Gyroscope_Z=DATA_Trans(FDCAN_RX_IMU[15],FDCAN_RX_IMU[16],FDCAN_RX_IMU[17],FDCAN_RX_IMU[18]);
			
		IMU_paket.Accelerometer_X=DATA_Trans(FDCAN_RX_IMU[19],FDCAN_RX_IMU[20],FDCAN_RX_IMU[21],FDCAN_RX_IMU[22]);  //线加速度
		IMU_paket.Accelerometer_Y=DATA_Trans(FDCAN_RX_IMU[23],FDCAN_RX_IMU[24],FDCAN_RX_IMU[25],FDCAN_RX_IMU[26]);
		IMU_paket.Accelerometer_Z=DATA_Trans(FDCAN_RX_IMU[27],FDCAN_RX_IMU[28],FDCAN_RX_IMU[29],FDCAN_RX_IMU[30]);

		IMU_paket.Magnetometer_X=DATA_Trans(FDCAN_RX_IMU[31],FDCAN_RX_IMU[32],FDCAN_RX_IMU[33],FDCAN_RX_IMU[34]);  //磁力计数据
		IMU_paket.Magnetometer_Y=DATA_Trans(FDCAN_RX_IMU[35],FDCAN_RX_IMU[36],FDCAN_RX_IMU[37],FDCAN_RX_IMU[38]);
		IMU_paket.Magnetometer_Z=DATA_Trans(FDCAN_RX_IMU[39],FDCAN_RX_IMU[40],FDCAN_RX_IMU[41],FDCAN_RX_IMU[42]);
			
		IMU_paket.Timestamp=timestamp(FDCAN_RX_IMU[55],FDCAN_RX_IMU[56],FDCAN_RX_IMU[57],FDCAN_RX_IMU[58]);   //时间戳
		}
		imutype=0;
 }
 return 0;
}
/*************************************************************************/

//void TX_FDCAN_IMU_Data(void)
