/*
 * Matrix_hub.h
 *
 *  Created on: 2023年3月18日
 *      Author: 25477
 */
/*
%% IMFORMATION
%% MATRIX_HUB
% Author: Xiping Yu
% Email:Amoiensis@outlook.com
% Github: https://github.com/Amoiensis/Matrix_hub
% Data: 2020.02.12
% Case: Matrix Operation
% Dtailed: the code_file of Matrix_hub
*/
#ifndef KALMAN_MATRIX_HUB_H_
#define KALMAN_MATRIX_HUB_H_


#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <limits.h>
#include "../kalman/state.h"
#include "../../Include/arm_math.h"

typedef struct _Kalman {
	float position;
	float vel;
	float acc;
} Kalman;

//typedef struct _Matrix {
//	/*Store Matrix
//	存储矩阵*/
//	int row;
//	int column;
//	MATRIX_TYPE * data;
//} Matrix;
//typedef struct _Elementary_Transformation{
//	/*Store the Operation of Elementary_Transformation
//	存储初等变化的运算过程*/
//	int minuend_line;
//	int subtractor_line;
//	TRANS_TYPE scale;
//	struct _Elementary_Transformation* forward_E_trans;
//	struct _Elementary_Transformation* next_E_trans;
//}Etrans_struct;
//
//typedef struct _Upper_triangular_transformation{
//	/*Store the result of Upper_triangular_transformation
//	存储上三角化的运算结果*/
//	Matrix* trans_matrix;
//	Matrix* Uptri_matrix;
//}Uptri_struct;
//
//typedef struct _Lower_triangular_transformation{
//	/*Store the result of Upper_triangular_transformation
//	存储下三角化的运算结果*/
//	Matrix* trans_matrix;
//	Matrix* Lowtri_matrix;
//}Lowtri_struct;
//
//typedef struct _Diagonalization_transformation{
//	/*Store the result of Upper_triangular_transformation
//	存储对角化化的运算结果*/
//	Matrix* trans_leftmatrix;
//	Matrix* Diatri_matrix;
//	Matrix* trans_rightmatrix;
//}Dia_struct;
//
//typedef struct _matrix_inverse_struct{
//	/*Store the result of matrix_inverse
//	存储求逆运算的中间结果，提高算法效率*/
//	Matrix* _matrix;
//	struct _Elementary_Transformation* _Etrans_head;
//}M_inv_struct;
//
//typedef struct _matrix_eigen_struct_single{
//	/*Store the result of matrix_eigen
//	存储求特征值运算的结果*/
//	Matrix* eigen_matrix;
//	MATRIX_TYPE eigen_value;
//}M_eigen_struct_temp;


//Matrix* Matrix_gen(int row, int column, MATRIX_TYPE* data);
//Matrix* Matrix_copy(Matrix* _mat_sourse);
//Matrix* M_mul(Matrix* _mat_left,Matrix* _mat_right);
//Matrix* M_I(int order);
//Matrix* M_add_sub(MATRIX_TYPE scale_mat_subed,Matrix* _mat_subed,MATRIX_TYPE scale_mat_minus,Matrix* _mat_minus);
//Matrix* M_Inverse(Matrix* _mat);
//Matrix* M_T(Matrix* _mat_source);
//Matrix* M_Zeros(int row, int column);
//Matrix* M_Ones(int row, int column);
//Matrix* M_pmuldiv(Matrix* _mat_left, Matrix* _mat_right,int operation);
//Uptri_struct* M_Uptri_4inv (Matrix* _mat_source);
//Matrix* M_Dia_Inv(Matrix* _mat_source);
//Lowtri_struct* M_Lowtri_4inv (Matrix* _mat_source);
//int M_E_trans(Matrix* _mat,Etrans_struct* _Etrans_,int line_setting);
//Matrix* Etrans_2_Inverse(Etrans_struct* _Etrans_,int order,int line_setting);
//int M_Swap(Matrix* _mat,int _line_1,int _line_2,int line_setting);
arm_status arm_mat_I3_f32(arm_matrix_instance_f32 * S);
arm_status arm_mat_zeros_f32(arm_matrix_instance_f32 * S,uint16_t nRows,int16_t nColumns);
void Kalman_Init();
arm_matrix_instance_f32* Kalman_Run(arm_matrix_instance_f32* RealMatrix);
Kalman* Kalman_Control_x(float32_t x_vel,float32_t x_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1);
Kalman* Kalman_Control_y(float32_t y_vel,float32_t y_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1);
Kalman* Kalman_Control_z(float32_t z_vel,float32_t z_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1);
#endif /* KALMAN_MATRIX_HUB_H_ */
