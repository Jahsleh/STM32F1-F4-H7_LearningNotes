#ifndef COMMU_LOCATION_H
#define COMMU_LOCATION_H

typedef enum
{
	Red_Material = 0x01,
	Green_Material,
	Blue_Material,
	Red_Ring,
	Green_Ring,
	Blue_Ring,
	Stop_Locate,
	Pack_Head = 0x0a,
	Pack_Tail = 0x0b,
}Locate_Commonds;

typedef struct
{
	float X,Y,Z;
}Target_Locate;

void Send_Cordinat(Target_Locate* Target);

#endif
