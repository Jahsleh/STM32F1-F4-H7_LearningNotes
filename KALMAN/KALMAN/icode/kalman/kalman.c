/*
 * Matrixhub.c
 *
 *  Created on: 2023年3月18日
 *      Author: 25477
 */
#include "Matrix_hub.h"




	   arm_matrix_instance_f32 *x_posperior,*x_prior,*Pk_prior,*Kk,*A,*H,*Pk_posperior;
	   float32_t _A[9] = { 1.0,0.01,0.0,0.0,1.0,0.01,0.0,0.0,1.0 };
	   float32_t _H[6] = { 0.0,1.0,0.0,0.0,0.0,1.0 };
	   float32_t _Pk_posperior[9] = { 0.1,0.0,0.0,0.0,0.1,0.0,0.0,0.0,0.1 };
	   float32_t _x_posperior[3] = {0.0,0.0,0.0};
	   float32_t _x_prior[3] = {0.0,0.0,0.0};
	   float32_t _Pk_prior[9] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};
	   float32_t _Kk[6] = {0.0,0.0,0.0,0.0,0.0,0.0};


	   Kalman *kalman_x,*kalman_y,*kalman_z;

	   arm_status arm_mat_I3_f32(arm_matrix_instance_f32 * S){
		   float32_t _I3[9] = {1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0};
		   arm_status status;
		   arm_mat_init_f32(S,3,3,_I3);
		   status = ARM_MATH_SUCCESS;
		   return(status);

	   }

	   arm_status arm_mat_zeros_f32(arm_matrix_instance_f32 * S,uint16_t nRows,int16_t nColumns){
		   float32_t _Zeros[nRows*nColumns];
		   arm_status status;
		   memset(_Zeros,0,nRows*nColumns);
		   arm_mat_init_f32(S,nRows,nColumns,_Zeros);
		   status = ARM_MATH_SUCCESS;
		   return(status);
	   }



	   void Kalman_Init(){
		   kalman_x->position = 0.0;
		   kalman_y->position = 0.0;
		   kalman_z->position = 0.0;
		   kalman_x->acc = 0.0;
		   kalman_y->acc = 0.0;
		   kalman_z->acc = 0.0;
		   kalman_x->vel = 0.0;
		   kalman_y->vel = 0.0;
		   kalman_z->vel = 0.0;
		   arm_mat_init_f32(A,3,3,_A);
		   arm_mat_init_f32(H,2,3,_H);
		   arm_mat_init_f32(Pk_posperior,3,3,_Pk_posperior);
		   arm_mat_init_f32(x_prior,3,1,_x_prior);
		   arm_mat_init_f32(x_posperior,3,1,_x_posperior);
		   arm_mat_init_f32(Pk_prior,3,3,_Pk_prior);
		   arm_mat_init_f32(Kk,3,2,_Kk);

	   }
	   arm_matrix_instance_f32* Kalman_Run(arm_matrix_instance_f32* RealMatrix){
		   arm_matrix_instance_f32 *A_T,*H_T,*tem1,*tem2,*tem3,*tem4,*tem5,*vertul,*num1,*den1,*den1_inv,*error,*M_I;
		   arm_mat_zeros_f32(A_T,3,3);
		   arm_mat_zeros_f32(H_T,3,2);
		   arm_mat_zeros_f32(tem1,3,3);
		   arm_mat_zeros_f32(tem2,2,3);
		   arm_mat_zeros_f32(tem3,3,1);
		   arm_mat_zeros_f32(tem4,3,3);
		   arm_mat_zeros_f32(tem5,3,3);
		   arm_mat_zeros_f32(vertul,2,1);
		   arm_mat_zeros_f32(num1,3,2);
		   arm_mat_zeros_f32(den1,2,2);
		   arm_mat_zeros_f32(den1_inv,2,2);
		   arm_mat_zeros_f32(error,2,1);
		   arm_mat_I3_f32(M_I);


		   //公式1
		   arm_mat_mult_f32(A,x_posperior,x_prior);//浮点数矩阵乘法
		   //公式2
		   arm_mat_trans_f32(A,A_T);//浮点数矩阵转置
		   arm_mat_mult_f32(A,Pk_posperior,tem1);//浮点数矩阵乘法
		   arm_mat_mult_f32(tem1,A_T,Pk_prior);//浮点数矩阵乘法
		   //公式3
		   arm_mat_trans_f32(H,H_T);//浮点数矩阵转置
		   arm_mat_mult_f32(Pk_prior,H_T,num1);//浮点数矩阵乘法
		   arm_mat_mult_f32(H,Pk_prior,tem2);//浮点数矩阵乘法
		   arm_mat_mult_f32(tem2,H_T,den1);//浮点数矩阵乘法
		   arm_mat_inverse_f32(den1,den1_inv);
		   arm_mat_mult_f32(num1,den1_inv,Kk);//浮点数矩阵乘法
		   //公式4
		   arm_mat_mult_f32(H,x_prior,vertul);//浮点数矩阵乘法
		   arm_mat_sub_f32(RealMatrix,vertul,error);//浮点数矩阵减法
		   arm_mat_mult_f32(Kk,error,tem3);//浮点数矩阵乘法
		   arm_mat_add_f32(x_prior,tem3,x_posperior);//矩阵加法
		   //公式5
		   arm_mat_mult_f32(Kk,H,tem4);//浮点数矩阵乘法
		   arm_mat_sub_f32(M_I,tem4,tem5);//浮点数矩阵减法
		   arm_mat_mult_f32(tem5,Pk_prior,Pk_posperior);//浮点数矩阵乘法
		   //数组封装传输
//		   int Size,Size1,Size2;
//		   Size2 = Pk_posperior->numCols*Pk_posperior->numRows;
//		   Size1 = x_posperior->numCols*x_posperior->numRows;
//		   Size = Size1+Size2;
//		   arm_matrix_instance_f32* NewMatrix;
//		   float32_t _NewMatrix[Size];
//		   for (int i = 0;i<Size;i++){
//			   if(i < Size1){
//				   _NewMatrix[i] = x_posperior->pData[i];
//			   }
//			   else{
//				   _NewMatrix[i] = x_posperior->pData[i-Size1];
//			   }
//		   }
//		   arm_mat_init_f32(NewMatrix,3,3,_NewMatrix);
		   return x_posperior;

	   }
	   Kalman* Kalman_Control_x(float32_t x_vel,float32_t x_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1){
		   arm_matrix_instance_f32 *virtual;
		   float32_t _virtual[2] = {x_vel,x_acc};
		   arm_mat_init_f32(virtual,2,1,_virtual);
//		   Size = NewMatrix->numRows*NewMatrix->numCols;
//		   for(int i =0;i<Size;i++){
//			   if(i<Size1){
//				   x_posperior->pData[i] = NewMatrix->pData[i];
//
//			   }
//			   else{
//				   Pk_posperior->pData[i-Size1] = NewMatrix->pData[i];
//			   }
//		   }
		   Kalman_Run(virtual);
		   kalman_x->acc = x_posperior->pData[2];
		   kalman_x->position = x_posperior->pData[0];
		   kalman_x->vel = x_posperior->pData[1];
		   return kalman_x;

	   }

	   Kalman* Kalman_Control_y(float32_t y_vel,float32_t y_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1){
		   arm_matrix_instance_f32 *virtual;
		   float32_t _virtual[2] = {y_vel,y_acc};
		   arm_mat_init_f32(virtual,2,1,_virtual);
//		   Size = NewMatrix->numRows*NewMatrix->numCols;
//		   for(int i =0;i<Size;i++){
//			   if(i<Size1){
//				   x_posperior->pData[i] = NewMatrix->pData[i];
//
//			   }
//			   else{
//				   Pk_posperior->pData[i-Size1] = NewMatrix->pData[i];
//			   }
//		   }
		   Kalman_Run(virtual);
		   kalman_y->acc = x_posperior->pData[2];
		   kalman_y->position = x_posperior->pData[0];
		   kalman_y->vel = x_posperior->pData[1];
		   return kalman_y;

	   }

	   Kalman* Kalman_Control_z(float32_t z_vel,float32_t z_acc,arm_matrix_instance_f32* NewMatrix,uint16_t Size1){
		   arm_matrix_instance_f32 *virtual;
		   float32_t _virtual[2] = {z_vel,z_acc};
		   arm_mat_init_f32(virtual,2,1,_virtual);
//		   Size = NewMatrix->numRows*NewMatrix->numCols;
//		   for(int i =0;i<Size;i++){
//			   if(i<Size1){
//				   x_posperior->pData[i] = NewMatrix->pData[i];
//
//			   }
//			   else{
//				   Pk_posperior->pData[i-Size1] = NewMatrix->pData[i];
//			   }
//		   }
		   Kalman_Run(virtual);
		   kalman_z->acc = x_posperior->pData[2];
		   kalman_z->position = x_posperior->pData[0];
		   kalman_z->vel = x_posperior->pData[1];
		   return kalman_z;

	   }

//
//		Matrix *x_posperior,*x_prior,*Pk_prior,*Kk,*A,*H,*Pk_posperior;
//		int row,column,row1,column1,row2,column2;
//		float dt = 0.01;
//		MATRIX_TYPE _A[3][3] = { {1.0,0.01,0.0},{0.0,1.0,0.01},{0.0,0.0,1.0} };
//		MATRIX_TYPE _H[2][3] = { {0.0,1.0,0.0},{0.0,0.0,1.0} };
//		MATRIX_TYPE _Pk_posperior[3][3] = { {0.1,0.0,0.0},{0.0,0.1,0.0},{0.0,0.0,0.1} };
//
//
//
//	void Kalman_Init(){
//		kalman_x->position = 0.0;
//		kalman_y->position = 0.0;
//		kalman_z->position = 0.0;
//		kalman_x->acc = 0.0;
//		kalman_y->acc = 0.0;
//		kalman_z->acc = 0.0;
//		kalman_x->vel = 0.0;
//		kalman_y->vel = 0.0;
//		kalman_z->vel = 0.0;
//
//		x_posperior = M_Zeros(3, 1);
//		x_prior = M_Zeros(3, 1);
//		Pk_prior = M_Zeros(3, 3);
//		Kk = M_Zeros(3, 2);
//
//		//特征矩阵
////		_A[3][3] = { {1.0,dt,0.0},{0.0,1.0,dt},{0.0,0.0,1.0} };
//		row = sizeof(_A) / sizeof(_A[0]);
//		column = sizeof(_A[0]) / sizeof(_A[0][0]);
//		A = Matrix_gen(row,column,(MATRIX_TYPE*)_A);
//		//观测矩阵
////		_H[2][3] = { {0.0,1.0,0.0},{0.0,0.0,1.0} };
//		row1 = sizeof(_H) / sizeof(_H[0]);
//		column1 = sizeof(_H[0]) / sizeof(_H[0][0]);
//		Matrix*  H = Matrix_gen(row1,column1,(MATRIX_TYPE*)_H);
//		//后验相关性矩阵
////		_Pk_posperior[3][3] = { {0.1,0.0,0.0},{0.0,0.1,0.0},{0.0,0.0,0.1} };
//		row2 = sizeof(_Pk_posperior) / sizeof(_Pk_posperior[0]);
//		column2 = sizeof(_Pk_posperior[0]) / sizeof(_Pk_posperior[0][0]);
//		Matrix*  Pk_posperior = Matrix_gen(row2,column2,(MATRIX_TYPE*)_Pk_posperior);
//
//	}
//	Matrix* Kalman_Run(Matrix* Real_Matrix){/*输入矩阵大小为2x1，分别表示速度和加速度*/
//		Matrix* num = M_Zeros(3, 2);
//		Matrix* den = M_Zeros(2, 2);
//		Matrix* vertul = M_Zeros(2, 1);
//		Matrix* error = M_Zeros(2, 1);
//		x_prior = M_mul(A,x_posperior);
//		Pk_prior = M_mul(M_mul(A,Pk_posperior),M_T(A));
//		num = M_mul(Pk_prior,M_T(H));//3x2
//		den = M_mul(M_mul(H,Pk_prior),M_T(H));//2x2
//		Kk = M_mul(num,M_Inverse(den));//3x2
//		vertul = M_mul(H,x_prior);//2x1
//		error = M_add_sub(1,Real_Matrix,1,vertul);//参数为1,1表示为减法，前减后 2x1
//		x_posperior = M_add_sub(1,x_prior,-1,M_mul(Kk,error));
//		Pk_posperior = M_mul(M_add_sub(1,M_I(3),1,M_mul(Kk,H)),Pk_prior);
//		return x_posperior;
//	}
//
//	Matrix* Matrix_gen(int row,int column,MATRIX_TYPE* data) {/*Generate Matrix Struct
//		导入_生成矩阵*/
//		Matrix* _mat = (Matrix*)malloc(sizeof(Matrix));
//		_mat->row = row;
//		_mat->column = column;
//		int size = _mat->row*_mat->column;
//		_mat->data = (MATRIX_TYPE*)malloc((size) * sizeof(MATRIX_TYPE));
//		int i;
//		for (i = 0; i<size; i++) {
//			_mat->data[i] = data[i];
//		}
//		return _mat;
//	}
//
//	Matrix* Matrix_copy(Matrix* _mat_sourse){/*Copy Mtrix(gen new one)
//		复制矩阵（生成新矩阵）*/
//		Matrix* _mat_copy = Matrix_gen(_mat_sourse->row,_mat_sourse->column,_mat_sourse->data);
//		return _mat_copy;
//	}
//
//	Matrix* M_add_sub(MATRIX_TYPE scale_mat_subed,Matrix* _mat_subed,MATRIX_TYPE scale_mat_minus,Matrix* _mat_minus){/*Add & Sub
//		矩阵加减法*/
//		Matrix* _mat_result = NULL;
//		if((_mat_subed->column == _mat_minus->column)&&(_mat_subed->row == _mat_minus->row)){
//			_mat_result = Matrix_copy(_mat_subed);
//			int size = (_mat_subed->row)*(_mat_subed->column),i;
//			for (i=0;i<size;i++){
//				_mat_result->data[i] = (_mat_result->data[i])*scale_mat_subed - (_mat_minus->data[i])*scale_mat_minus;
//			}
//		}
//		return _mat_result;
//	}
//
//	Matrix* M_I(int order){/*Generate I _matrix
//		生成单位矩阵*/
//		Matrix* I_mat = (Matrix*)malloc(sizeof(Matrix));
//		I_mat->column = order;
//		I_mat->row = order;
//		int size = order*order,i;
//		MATRIX_TYPE* data = (MATRIX_TYPE*)malloc((size) * sizeof(MATRIX_TYPE));
//		for(i=0;i<size;i++){
//			data[i] = 0;
//		}
//		for(i=0;i<order;i++){
//			data[i*(order+1)] = 1;
//		}
//		I_mat->data = data;
//		return I_mat;
//	}
//
//	Matrix* M_mul(Matrix* _mat_left,Matrix* _mat_right){/*Matrix Multiply
//		矩阵乘法
//		_mat_result = _mat_left*_mat_right */
//		/*Determine_Matrix_Dimensions*/
//		Matrix* _mat_result = NULL;
//		if (_mat_left->column == _mat_right->row){
//			_mat_result = (Matrix*)malloc(sizeof(Matrix));
//			int row = _mat_left->row;
//			int mid = _mat_left->column;
//			int column = _mat_right->column;
//			int i,j,k;
//			MATRIX_TYPE* _data = (MATRIX_TYPE*)malloc((row*column)*sizeof(MATRIX_TYPE));
//			MATRIX_TYPE temp = 0;
//			/*Ergodic*/
//			for(i=0;i<row;i++){
//				for(j=0;j<column;j++){
//					/*Caculate Element*/
//					temp = 0;
//					for (k=0;k<mid;k++){
//						temp += (_mat_left->data[i*mid+k])*(_mat_right->data[k*column+j]);
//					}
//					_data[i*column+j] = temp;
//				}
//			}
//			_mat_result->row = row;
//			_mat_result->column = column;
//			_mat_result->data = _data;
//		}
//
//		return _mat_result;
//	}
//
//	Uptri_struct* M_Uptri_4inv (Matrix* _mat_source){/*Upper_triangular_transformation_for_Inverse
//		上三角化_求逆使用*/
//		Matrix* _mat = Matrix_copy(_mat_source);
//		int i,j,k,flag;
//		Etrans_struct* _Etrans_temp_last = NULL;
//		Etrans_struct*_Etrans_temp_head = NULL;
//
//		/*初等变换*/
//		for(i=0;i<_mat->column;i++){
//			for(j=i+1;j<_mat->row;j++){
//				flag = 0;
//				Etrans_struct* _Etrans_temp = (Etrans_struct*)malloc(sizeof(Etrans_struct));
//				_Etrans_temp->minuend_line = j+1;
//				_Etrans_temp->subtractor_line = i+1;
//				if ((_mat->data[(_mat->column)*i+i])!= 0){
//					_Etrans_temp->scale = (_mat->data[(_mat->column)*j+i])/(_mat->data[(_mat->column)*i+i]);
//				}else{
//					_Etrans_temp->scale = 0;
//					for(k=i+1;k<_mat->row;k++){
//						flag = 1;//无可替代行
//						if((_mat->data[(_mat->column)*k+i])!=0){
//							_Etrans_temp->minuend_line = -(i+1);
//							_Etrans_temp->subtractor_line = -(k+1);
//							flag = 2;//表示能够替换行
//							break;
//						}
//					}
//					if(flag == 1){
//						break;
//					}
//				}
//				_Etrans_temp->forward_E_trans = NULL;
//				_Etrans_temp->next_E_trans = NULL;
//				//if (j==1){
//				if(_Etrans_temp_head ==NULL){
//					_Etrans_temp_head = _Etrans_temp;
//					_Etrans_temp->forward_E_trans = NULL;
//				}else{
//					_Etrans_temp->forward_E_trans = _Etrans_temp_last;
//
//				}
//				if ((i+1)==_mat->column){
//						_Etrans_temp->next_E_trans = NULL;
//				}else{
//					if (_Etrans_temp_last != NULL){
//						_Etrans_temp_last->next_E_trans = _Etrans_temp;
//					}
//				}
//				M_E_trans(_mat,_Etrans_temp,_ROW_);
//				//M_print(_mat); //显示具体矩阵
//				_Etrans_temp_last = _Etrans_temp;
//
//				if(flag==2){
//						i = i-1;
//						break;
//				}
//			}
//		}
//		Matrix* trans_mat = Etrans_2_Inverse(_Etrans_temp_head,_mat->row,_ROW_);
//		Uptri_struct* _Uptri = (Uptri_struct*)malloc(sizeof(Uptri_struct));
//		_Uptri->trans_matrix = trans_mat;
//		_Uptri->Uptri_matrix = _mat;
//	//	M_inv_struct* _Uptri =  (M_inv_struct*)malloc(sizeof(M_inv_struct));
//	//	 _Uptri->_matrix = _mat;
//	//	 _Uptri->_Etrans_head = _Etrans_temp_head;
//	//	printf(">>Uptri(Matrix_%x)=\n",_mat_source);
//	//	printf("\tMatrix_%x * Matrix_%x\n",_mat,trans_mat);
//		return _Uptri;
//	}
//
//	int M_E_trans(Matrix* _mat,Etrans_struct* _Etrans_,int line_setting){/*Element teransfor Matrix
//		对矩阵初等变换*/
//	/*lin3_sstting 设置是行初等变换还是列初等变换*/
//		int line_num,i;
//		if (line_setting == _ROW_){
//			/*行初等变换*/
//			line_num = _mat->column;
//			if (_Etrans_->scale){
//				for(i=0;i<line_num;i++){
//					_mat->data[(_Etrans_->minuend_line-1)*(_mat->column)+i] -= (_Etrans_->scale)*(_mat->data[(_Etrans_->subtractor_line-1)*(_mat->column)+i]);
//
//				}
//			}else{
//				if((_Etrans_->minuend_line <0)&&(_Etrans_->subtractor_line<0)){/*交换*/
//					M_Swap(_mat,-(_Etrans_->minuend_line),-(_Etrans_->subtractor_line),line_setting);
//				}
//			}
//		}else{
//			/*列初等变换*/
//			line_num = _mat->row;
//			if (_Etrans_->scale){
//				for(i=0;i<line_num;i++){
//				_mat->data[(_Etrans_->minuend_line-1)+(_mat->column)*i] -= (_Etrans_->scale)*(_mat->data[(_Etrans_->subtractor_line-1)+(_mat->column)*i]);
//				}
//			}else{
//				if((_Etrans_->minuend_line <0)&&(_Etrans_->subtractor_line<0)){/*交换*/
//					M_Swap(_mat,-(_Etrans_->minuend_line),-(_Etrans_->subtractor_line),line_setting);
//				}
//			}
//		}
//		return 0;
//	}
//
//	int M_Swap(Matrix* _mat,int _line_1,int _line_2,int line_setting){/*Swap Line
//		交换指定行和列*/
//		_line_1 = _line_1-1;
//		_line_2 = _line_2-1;
//		int i;
//		MATRIX_TYPE temp;
//		if (line_setting == _ROW_){
//			if((_line_1<_mat->row)&&(_line_2<_mat->row)){
//				for (i=0;i<(_mat->column);i++){
//					temp = _mat->data[_line_1*(_mat->column)+i];
//					_mat->data[_line_1*(_mat->column)+i] = _mat->data[_line_2*(_mat->column)+i];
//					_mat->data[_line_2*(_mat->column)+i] = temp;
//					}
//				}
//		}else{
//			if((_line_1<_mat->column)&&(_line_2<_mat->column)){
//				for (i=0;i<(_mat->row);i++){
//					temp = _mat->data[_line_1+(_mat->column)*i];
//					_mat->data[_line_1+(_mat->column)*i] = _mat->data[_line_2+(_mat->column)*i];
//					_mat->data[_line_2+(_mat->column)*i] = temp;
//				}
//			}
//		}
//		return 0;
//	}
//
//	Matrix* Etrans_2_Inverse(Etrans_struct* _Etrans_,int order,int line_setting){/*Inverse_Element_trans_to_Matrix
//		基本变换转矩阵的转置*/
//	//	if (_mat_sourse == NULL){
//			Matrix* _mat_result = M_I(order);
//			Etrans_struct* temp_Etrans = _Etrans_;
//			do{
//				M_E_trans(_mat_result,temp_Etrans,line_setting);
//				temp_Etrans = temp_Etrans->next_E_trans;
//			}while(temp_Etrans!=NULL);
//			return _mat_result;
//	//	}else{
//	//		Matrix* _mat_result = _mat_sourse;//M_I(order);
//	//		Etrans_struct* temp_Etrans = _Etrans_;
//	//		do{
//	//			M_E_trans(_mat_result,temp_Etrans,line_setting);
//	//			temp_Etrans = temp_Etrans->next_E_trans;
//	//		}while(temp_Etrans!=NULL);
//	//		return _mat_result;
//	//	}
//	}
//
//	Lowtri_struct*  M_Lowtri_4inv (Matrix* _mat_source){/*_Lower_triangular_transformation_for_Inverse
//		下三角化_求逆使用*/
//		Matrix* _mat = Matrix_copy(_mat_source);
//		int i,j,k,flag;
//		Etrans_struct* _Etrans_temp_last = NULL;
//		Etrans_struct*_Etrans_temp_head = NULL;
//		for(i=0;i<_mat->row;i++){
//			for(j=i+1;j<_mat->column;j++){
//				flag = 0;
//				Etrans_struct* _Etrans_temp = (Etrans_struct*)malloc(sizeof(Etrans_struct));
//				_Etrans_temp->minuend_line = j+1;
//				_Etrans_temp->subtractor_line = i+1;
//
//
//				if ((_mat->data[(_mat->column)*i+i])!= 0){
//					_Etrans_temp->scale = (_mat->data[(_mat->column)*i+j])/(_mat->data[(_mat->column)*i+i]);;
//				}else{
//					_Etrans_temp->scale = 0;
//					for(k=i+1;k<_mat->row;k++){
//						flag = 1;//无可替代行
//						if((_mat->data[(_mat->column)*k+i])!=0){
//							_Etrans_temp->minuend_line = -(i+1);
//							_Etrans_temp->subtractor_line = -(k+1);
//							flag = 2;//表示能够替换行
//							break;
//						}
//					}
//					if(flag == 1){
//						break;
//					}
//				}
//
//				_Etrans_temp->forward_E_trans = NULL;
//				_Etrans_temp->next_E_trans = NULL;
//				if (_Etrans_temp_head ==NULL){
//					_Etrans_temp_head = _Etrans_temp;
//					_Etrans_temp->forward_E_trans = NULL;
//				}else{
//					_Etrans_temp->forward_E_trans = _Etrans_temp_last;
//				}
//				if ((i+1)==_mat->column){
//						_Etrans_temp->next_E_trans = NULL;
//				}else{
//					if (_Etrans_temp_last != NULL){
//						_Etrans_temp_last->next_E_trans = _Etrans_temp;
//					}
//				}
//				M_E_trans(_mat,_Etrans_temp,_COLUMN_);
//				//M_print(_mat); //显示具体矩阵
//				_Etrans_temp_last = _Etrans_temp;
//				if(flag==2){
//						i = i-1;
//						break;
//				}
//			}
//		}
//		Matrix* trans_mat = Etrans_2_Inverse(_Etrans_temp_head,_mat->row,_COLUMN_);
//		Lowtri_struct* _Lowtri = (Lowtri_struct*)malloc(sizeof(Lowtri_struct));
//		_Lowtri->trans_matrix = trans_mat;
//		_Lowtri->Lowtri_matrix = _mat;
//
//
//		return _Lowtri;
//	}
//
//	Matrix* M_Dia_Inv(Matrix* _mat_source){/*M_Inv for Dia_matrix
//		对角矩阵求逆*/
//		Matrix* _mat_inv = NULL;
//		if(_mat_source->row == _mat_source->column){
//			_mat_inv = Matrix_copy(_mat_source);
//			MATRIX_TYPE* data = _mat_inv->data;
//			int i,order = _mat_source->column;
//			for(i=0;i<order;i++){
//				(data)[i*(order+1)] = 1/(data[i*(order+1)]);
//			}
//		}
//		return _mat_inv;
//	}
//
//	Matrix* M_Inverse(Matrix* _mat){/*Matrix_Inverse
//		矩阵求逆*/
//		Uptri_struct* _Uptri_  =  M_Uptri_4inv(_mat);
//		Lowtri_struct* _Lowtri_ =  M_Lowtri_4inv(_Uptri_->Uptri_matrix);
//		Matrix* _mat_dia_inv = M_Dia_Inv(_Lowtri_->Lowtri_matrix);
//		Matrix* _mat_inv = M_mul(M_mul(_Lowtri_->trans_matrix,_mat_dia_inv),_Uptri_->trans_matrix);
//
//		return _mat_inv;
//	}
//
//
//	Matrix* M_T(Matrix* _mat_source){/*Transpose
//		转置*/
//		Matrix* _mat = (Matrix*)malloc(sizeof(Matrix));
//		_mat->column = _mat_source->row;
//		_mat->row = _mat_source->column ;
//		MATRIX_TYPE* data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE)*(_mat->column)*(_mat->row));
//		_mat->data = data;
//		int i,j;
//		for (i=0;i<(_mat->row);i++){
//			for(j=0;j<_mat->column;j++){
//				data[i*(_mat->column)+j] = _mat_source->data[j*(_mat_source->column)+i];
//			}
//		}
//		return _mat;
//	}
//
//	Matrix* M_Zeros(int row, int column){/*Generate Zeros _matrix
//		生成全零矩阵*/
//		Matrix* Zero_mat = (Matrix*)malloc(sizeof(Matrix));
//		Zero_mat->column = column;
//		Zero_mat->row = row;
//		int size = row*column,i;
//		MATRIX_TYPE* data = (MATRIX_TYPE*)malloc((size) * sizeof(MATRIX_TYPE));
//		for(i=0;i<size;i++){
//			data[i] = 0;
//		}
//		Zero_mat->data = data;
//		return Zero_mat;
//	}
//
//	Matrix* M_Ones(int row, int column){/*Generate Ones _matrix
//		生成全一矩阵*/
//		Matrix* Zero_mat = (Matrix*)malloc(sizeof(Matrix));
//		Zero_mat->row = row;
//		Zero_mat->column = column;
//		int size = row*column,i;
//		MATRIX_TYPE* data = (MATRIX_TYPE*)malloc((size) * sizeof(MATRIX_TYPE));
//		for(i=0;i<size;i++){
//			data[i] = 1;
//		}
//		Zero_mat->data = data;
//		return Zero_mat;
//	}
//
//
//	Matrix* M_pmuldiv(Matrix* _mat_left, Matrix* _mat_right,int operation){/*Point Mul and Div
//		矩阵点乘/点除*/
//		Matrix* mat_result = (Matrix*)malloc(sizeof(Matrix));
//		int i,size_mat = (_mat_left->row)*(_mat_left->column);
//		mat_result->row = (_mat_left->row);
//		mat_result->column = (_mat_left->column);
//		MATRIX_TYPE* data = (MATRIX_TYPE*)malloc(sizeof(MATRIX_TYPE)*size_mat);
//		if (operation == _MUL_){
//			for (i=0;i<size_mat;i++){
//					data[i] = (_mat_left->data[i])*(_mat_right->data[i]);
//			}
//		}else{
//			if (operation == _DIV_){
//				for (i=0;i<size_mat;i++){
//					if (_mat_right->data[i]!=0){
//						data[i] = (_mat_left->data[i])/(_mat_right->data[i]);
//					} else{
//						data[i] = _INFINITE_;
//					}
//
//				}
//			}
//		}
//		mat_result->data = data;
//		return mat_result;
//	}
