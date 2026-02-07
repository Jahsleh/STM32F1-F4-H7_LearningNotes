#include "arm_math.h"

//定义三个矩阵结构体，内部包含行数、列数和矩阵实体成员
arm_matrix_instance_f32 C33_RMatrix_ins;// 矩阵1
arm_matrix_instance_f32 C33_Mes_ins;    //矩阵2
arm_matrix_instance_f32 C33_XYZ_ins;    //矩阵3

//定义三个矩阵，必须是转成一维矩阵
float R_Matrix[9] = {
	2,4,1,
	8,3,9,
	7,5,6,
}; 
float Mes_XYZ[9] = {
	5,2,3,
	1,2,7,
	2,6,8,
}; 
float XYZ[9];

void Test(void)
{
	arm_mat_init_f32(&C33_RMatrix_ins,3,3,(float32_t*)R_Matrix);
	arm_mat_init_f32(&C33_Mes_ins,3,3,(float32_t*)Mes_XYZ);
	arm_mat_init_f32(&C33_XYZ_ins,3,3,(float32_t*)XYZ);
	
	arm_mat_mult_f32(&C33_RMatrix_ins,&C33_Mes_ins,&C33_XYZ_ins);
}
