/*
 * Matrixhub.c
 *
 *  Created on: 2023骞?鏈?8鏃?
 *      Author: 25477
 */
#include "Matrix_hub.h"


arm_matrix_instance_f32 x_posperior,x_prior,Pk_prior,Kk,Q,R,A,H,Pk_posperior;
arm_matrix_instance_f32 current_x,current_Pk_x,current_y,current_Pk_y;
arm_matrix_instance_f32 A_T,H_T,tem1,tem2,tem3,tem4,tem5,tem6,vertul,num1,den1,den2,den2_inv,error,M_I;

float32_t _A[9] = { 1.0,0.098,0.0048,0.0,1.0,0.098,0.0,0.0,1.0 };
float32_t _H[6] = { 0.0,1.0,0.0,0.0,0.0,1.0 };
float32_t _Pk_posperior[9] = { 0.1,0.0,0.0,0.0,0.1,0.0,0.0,0.0,0.1 };
float32_t _x_posperior[3] = {0.0,0.0,0.0};
float32_t _x_prior[3] = {0.0,0.0,0.0};
float32_t _Pk_prior[9] = {0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};
float32_t _Kk[6] = {0.0,0.0,0.0,0.0,0.0,0.0};
float32_t _Q[9] = {0.1,0,0,0,0.1,0,0,0,0.1};
float32_t _R[4] = {0.01,0,0,0.01};
float32_t _current_x[3] = {0.0,0.0,0.0};
float32_t _current_y[3] = {0.0,0.0,0.0};
float32_t _current_Pk_x[9] = { 0.1,0.0,0.0,0.0,0.1,0.0,0.0,0.0,0.1 };
float32_t _current_Pk_y[9] = { 0.1,0.0,0.0,0.0,0.1,0.0,0.0,0.0,0.1 };
Kalman kalman_x,kalman_y;
float32_t _I3[9] = {1.0,0.0,0.0,0.0,1.0,0.0,0.0,0.0,1.0};
arm_status arm_mat_I3_f32(arm_matrix_instance_f32 * S){

	arm_status status;
	arm_mat_init_f32(S,3,3,_I3);
	status = ARM_MATH_SUCCESS;
	return(status);

	   }

	   /**
	    * @brief copy_student 鎵ц娣辨嫹璐濇搷浣?
	    * @param to
	    * @param from
	    */
	void copy_deep(arm_matrix_instance_f32 *to, arm_matrix_instance_f32 *from,int flag)
	{
		 // 缁撴瀯浣撳唴瀛樻嫹璐?
		 // 璇ユ嫹璐濇槸娴呮嫹璐?
	 to->numCols = from->numCols;
	 to->numRows = from->numRows;

		 // 缁撴瀯浣撶洿鎺ヨ祴鍊?, 涓庝笂闈㈢殑浠ｇ爜浣滅敤鐩稿悓
		 // 璇ユ嫹璐濅篃鏄祬鎷疯礉
		 //*to = *from;
		 // 閲嶆柊涓?address 鍒嗛厤鍐呭瓨

		 // 灏?from 涓殑鍦板潃瀛楃涓叉暟鎹?鎷疯礉鍒?to 涓?

		 for(int i=0;i<flag;i++){
			 to->pData[i] = from->pData[i];
		 }
	}


	arm_status arm_mat_zeros_f32(arm_matrix_instance_f32 * S,uint16_t nRows,int16_t nColumns){
	 float32_t _Zeros[nRows*nColumns];
	 arm_status status;
	 memset(_Zeros,0,nRows*nColumns);
	 arm_mat_init_f32(S,nRows,nColumns,_Zeros);
	 status = ARM_MATH_SUCCESS;
	 return(status);
	}

#include "GetData.h"
extern struct Acc acc1;

	void Kalman_Init(void){
		acc1.X_acc = 0;
		acc1.Y_acc = 0;
		
	 kalman_x.position = 0.0;
	 kalman_y.position = 0.0;

	 kalman_x.acc = 0.0;
	 kalman_y.acc = 0.0;

	 kalman_x.vel = 0.0;
	 kalman_y.vel = 0.0;
		
	 arm_mat_init_f32(&A,3,3,_A);
	 arm_mat_init_f32(&H,2,3,_H);
	 arm_mat_init_f32(&Pk_posperior,3,3,_Pk_posperior);
	 arm_mat_init_f32(&x_prior,3,1,_x_prior);
	 arm_mat_init_f32(&x_posperior,3,1,_x_posperior);
	 arm_mat_init_f32(&Pk_prior,3,3,_Pk_prior);
	 arm_mat_init_f32(&Kk,3,2,_Kk);
	 arm_mat_init_f32(&Q,3,3,_Q);
	 arm_mat_init_f32(&R,2,2,_R);
	 arm_mat_init_f32(&current_x,3,1,_current_x);
	 arm_mat_init_f32(&current_y,3,1,_current_y);
	 arm_mat_init_f32(&current_Pk_x,3,3,_current_Pk_x);
	 arm_mat_init_f32(&current_Pk_y,3,3,_current_Pk_y);

	}
	void Kalman_Realize(arm_matrix_instance_f32 RealMatrix){
	 float32_t _A_T[9],_H_T[6],_tem1[9],_tem2[6],_tem3[3],_tem4[9],_tem5[9],_tem6[9],_vertul[2],_num1[6],_den1[4],_den2[4],_den2_inv[4],_error[2];

	 arm_mat_init_f32(&A_T,3,3,_A_T);
	 arm_mat_init_f32(&H_T,3,2,_H_T);
	 arm_mat_init_f32(&tem1,3,3,_tem1);
	 arm_mat_init_f32(&tem2,2,3,_tem2);
	 arm_mat_init_f32(&tem3,3,1,_tem3);
	 arm_mat_init_f32(&tem4,3,3,_tem4);
	 arm_mat_init_f32(&tem5,3,3,_tem5);
	 arm_mat_init_f32(&tem6,3,3,_tem6);
	 arm_mat_init_f32(&vertul,2,1,_vertul);
	 arm_mat_init_f32(&num1,3,2,_num1);
	 arm_mat_init_f32(&den1,2,2,_den1);
	 arm_mat_init_f32(&den2,2,2,_den2);
	 arm_mat_init_f32(&den2_inv,2,2,_den2_inv);
	 arm_mat_init_f32(&error,2,1,_error);
	 arm_mat_I3_f32(&M_I);
	 if(fabs(RealMatrix.pData[1])<0.1)RealMatrix.pData[1] = 0;
	 x_posperior.pData[2] = RealMatrix.pData[1];
	 //鍏紡1
	 arm_mat_mult_f32(&A,&x_posperior,&x_prior);//娴偣鏁扮煩闃典箻娉?
//		printf("kalmanin:%f,%f,%f\n",x_prior.pData[0],x_prior.pData[1],x_prior.pData[2]);
	 //鍏紡2
	 arm_mat_trans_f32(&A,&A_T);//娴偣鏁扮煩闃佃浆缃?
	 arm_mat_mult_f32(&A,&Pk_posperior,&tem1);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_mult_f32(&tem1,&A_T,&tem6);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_add_f32(&tem6,&Q,&Pk_prior);//鐭╅樀鍔犳硶
	 //鍏紡3
	 arm_mat_trans_f32(&H,&H_T);//娴偣鏁扮煩闃佃浆缃?
	 arm_mat_mult_f32(&Pk_prior,&H_T,&num1);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_mult_f32(&H,&Pk_prior,&tem2);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_mult_f32(&tem2,&H_T,&den1);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_add_f32(&den1,&R,&den2);//鐭╅樀鍔犳硶
	 arm_mat_inverse_f32(&den2,&den2_inv);
	 arm_mat_mult_f32(&num1,&den2_inv,&Kk);//娴偣鏁扮煩闃典箻娉?
	 //鍏紡4
	 arm_mat_mult_f32(&H,&x_prior,&vertul);//娴偣鏁扮煩闃典箻娉?

	 arm_mat_sub_f32(&RealMatrix,&vertul,&error);//娴偣鏁扮煩闃靛噺娉?
//	 printf("error:%f,%f\n",error.pData[0],error.pData[1]);
	 arm_mat_mult_f32(&Kk,&error,&tem3);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_add_f32(&x_prior,&tem3,&x_posperior);//鐭╅樀鍔犳硶
	 //鍏紡5
	 arm_mat_mult_f32(&Kk,&H,&tem4);//娴偣鏁扮煩闃典箻娉?
	 arm_mat_sub_f32(&M_I,&tem4,&tem5);//娴偣鏁扮煩闃靛噺娉?
	 arm_mat_mult_f32(&tem5,&Pk_prior,&Pk_posperior);//娴偣鏁扮煩闃典箻娉?
	////		   //鏁扮粍灏佽浼犺緭
	////		   int Size,Size1,Size2;
	////		   Size2 = Pk_posperior->numCols*Pk_posperior->numRows;
	////		   Size1 = x_posperior->numCols*x_posperior->numRows;
	////		   Size = Size1+Size2;
	////		   arm_matrix_instance_f32* NewMatrix;
	////		   float32_t _NewMatrix[Size];
	////		   for (int i = 0;i<Size;i++){
	////			   if(i < Size1){
	////				   _NewMatrix[i] = x_posperior->pData[i];
	////			   }
	////			   else{
	////				   _NewMatrix[i] = x_posperior->pData[i-Size1];
	////			   }
	////		   }
	////		   arm_mat_init_f32(NewMatrix,3,3,_NewMatrix);
	//		   return x_posperior;

	}
	Kalman* Kalman_Control_x(float32_t x_vel,float32_t x_acc){
	 arm_matrix_instance_f32 vir;
	 float32_t _vir[2] = {x_vel,x_acc};
	 arm_mat_init_f32(&vir,2,1,_vir);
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
//	 printf("kalman get:%f,%f\n",x_vel,x_acc);
	 copy_deep(&x_posperior,&current_x,3);
	 copy_deep(&Pk_posperior,&current_Pk_x,9);
//	 printf("kalmanin:%f,%f\n",_vir[0],_vir[1]);
	 Kalman_Realize(vir);
//	 printf("kalman:%f,%f,%f\n",_x_posperior[0],_x_posperior[2],_x_posperior[2]);
	 copy_deep(&current_x,&x_posperior,3);
	 copy_deep(&current_Pk_x,&Pk_posperior,9);
	 kalman_x.acc = x_posperior.pData[2];
	 kalman_x.position = x_posperior.pData[0];
	 kalman_x.vel = x_posperior.pData[1];

	 return &kalman_x;

	}

	Kalman* Kalman_Control_y(float32_t y_vel,float32_t y_acc){
	 arm_matrix_instance_f32 vir;
	 float32_t _vir[2] = {y_vel,y_acc};
	 arm_mat_init_f32(&vir,2,1,_vir);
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
	 copy_deep(&x_posperior,&current_y,3);
	 copy_deep(&Pk_posperior,&current_Pk_y,9);
	 Kalman_Realize(vir);
	 copy_deep(&current_y,&x_posperior,3);
	 copy_deep(&current_Pk_y,&Pk_posperior,9);
	 kalman_y.acc = x_posperior.pData[2];
	 kalman_y.position = x_posperior.pData[0];
	 kalman_y.vel = x_posperior.pData[1];
	 return &kalman_y;

	}

//	   Kalman* Kalman_Control_z(float32_t z_vel,float32_t z_acc){
//		   arm_matrix_instance_f32 vir;
//		   float32_t _vir[2] = {z_vel,z_acc};
//		   arm_mat_init_f32(&vir,2,1,_vir);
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
//		   Kalman_Realize(vir);
//
//		   kalman_z.acc = x_posperior.pData[2];
//		   kalman_z.position = x_posperior.pData[0];
//		   kalman_z.vel = x_posperior.pData[1];
//		   return &kalman_z;
//
//	   }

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
//		//鐗瑰緛鐭╅樀
////		_A[3][3] = { {1.0,dt,0.0},{0.0,1.0,dt},{0.0,0.0,1.0} };
//		row = sizeof(_A) / sizeof(_A[0]);
//		column = sizeof(_A[0]) / sizeof(_A[0][0]);
//		A = Matrix_gen(row,column,(MATRIX_TYPE*)_A);
//		//瑙傛祴鐭╅樀
////		_H[2][3] = { {0.0,1.0,0.0},{0.0,0.0,1.0} };
//		row1 = sizeof(_H) / sizeof(_H[0]);
//		column1 = sizeof(_H[0]) / sizeof(_H[0][0]);
//		Matrix*  H = Matrix_gen(row1,column1,(MATRIX_TYPE*)_H);
//		//鍚庨獙鐩稿叧鎬х煩闃?
////		_Pk_posperior[3][3] = { {0.1,0.0,0.0},{0.0,0.1,0.0},{0.0,0.0,0.1} };
//		row2 = sizeof(_Pk_posperior) / sizeof(_Pk_posperior[0]);
//		column2 = sizeof(_Pk_posperior[0]) / sizeof(_Pk_posperior[0][0]);
//		Matrix*  Pk_posperior = Matrix_gen(row2,column2,(MATRIX_TYPE*)_Pk_posperior);
//
//	}
//	Matrix* Kalman_Run(Matrix* Real_Matrix){/*杈撳叆鐭╅樀澶у皬涓?x1锛屽垎鍒〃绀洪€熷害鍜屽姞閫熷害*/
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
//		error = M_add_sub(1,Real_Matrix,1,vertul);//鍙傛暟涓?,1琛ㄧず涓哄噺娉曪紝鍓嶅噺鍚?2x1
//		x_posperior = M_add_sub(1,x_prior,-1,M_mul(Kk,error));
//		Pk_posperior = M_mul(M_add_sub(1,M_I(3),1,M_mul(Kk,H)),Pk_prior);
//		return x_posperior;
//	}
//
//	Matrix* Matrix_gen(int row,int column,MATRIX_TYPE* data) {/*Generate Matrix Struct
//		瀵煎叆_鐢熸垚鐭╅樀*/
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
//		澶嶅埗鐭╅樀锛堢敓鎴愭柊鐭╅樀锛?/
//		Matrix* _mat_copy = Matrix_gen(_mat_sourse->row,_mat_sourse->column,_mat_sourse->data);
//		return _mat_copy;
//	}
//
//	Matrix* M_add_sub(MATRIX_TYPE scale_mat_subed,Matrix* _mat_subed,MATRIX_TYPE scale_mat_minus,Matrix* _mat_minus){/*Add & Sub
//		鐭╅樀鍔犲噺娉?/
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
//		鐢熸垚鍗曚綅鐭╅樀*/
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
//		鐭╅樀涔樻硶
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
//		涓婁笁瑙掑寲_姹傞€嗕娇鐢?/
//		Matrix* _mat = Matrix_copy(_mat_source);
//		int i,j,k,flag;
//		Etrans_struct* _Etrans_temp_last = NULL;
//		Etrans_struct*_Etrans_temp_head = NULL;
//
//		/*鍒濈瓑鍙樻崲*/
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
//						flag = 1;//鏃犲彲鏇夸唬琛?
//						if((_mat->data[(_mat->column)*k+i])!=0){
//							_Etrans_temp->minuend_line = -(i+1);
//							_Etrans_temp->subtractor_line = -(k+1);
//							flag = 2;//琛ㄧず鑳藉鏇挎崲琛?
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
//				//M_print(_mat); //鏄剧ず鍏蜂綋鐭╅樀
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
//		瀵圭煩闃靛垵绛夊彉鎹?/
//	/*lin3_sstting 璁剧疆鏄鍒濈瓑鍙樻崲杩樻槸鍒楀垵绛夊彉鎹?/
//		int line_num,i;
//		if (line_setting == _ROW_){
//			/*琛屽垵绛夊彉鎹?/
//			line_num = _mat->column;
//			if (_Etrans_->scale){
//				for(i=0;i<line_num;i++){
//					_mat->data[(_Etrans_->minuend_line-1)*(_mat->column)+i] -= (_Etrans_->scale)*(_mat->data[(_Etrans_->subtractor_line-1)*(_mat->column)+i]);
//
//				}
//			}else{
//				if((_Etrans_->minuend_line <0)&&(_Etrans_->subtractor_line<0)){/*浜ゆ崲*/
//					M_Swap(_mat,-(_Etrans_->minuend_line),-(_Etrans_->subtractor_line),line_setting);
//				}
//			}
//		}else{
//			/*鍒楀垵绛夊彉鎹?/
//			line_num = _mat->row;
//			if (_Etrans_->scale){
//				for(i=0;i<line_num;i++){
//				_mat->data[(_Etrans_->minuend_line-1)+(_mat->column)*i] -= (_Etrans_->scale)*(_mat->data[(_Etrans_->subtractor_line-1)+(_mat->column)*i]);
//				}
//			}else{
//				if((_Etrans_->minuend_line <0)&&(_Etrans_->subtractor_line<0)){/*浜ゆ崲*/
//					M_Swap(_mat,-(_Etrans_->minuend_line),-(_Etrans_->subtractor_line),line_setting);
//				}
//			}
//		}
//		return 0;
//	}
//
//	int M_Swap(Matrix* _mat,int _line_1,int _line_2,int line_setting){/*Swap Line
//		浜ゆ崲鎸囧畾琛屽拰鍒?/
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
//		鍩烘湰鍙樻崲杞煩闃电殑杞疆*/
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
//		涓嬩笁瑙掑寲_姹傞€嗕娇鐢?/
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
//						flag = 1;//鏃犲彲鏇夸唬琛?
//						if((_mat->data[(_mat->column)*k+i])!=0){
//							_Etrans_temp->minuend_line = -(i+1);
//							_Etrans_temp->subtractor_line = -(k+1);
//							flag = 2;//琛ㄧず鑳藉鏇挎崲琛?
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
//				//M_print(_mat); //鏄剧ず鍏蜂綋鐭╅樀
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
//		瀵硅鐭╅樀姹傞€?/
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
//		鐭╅樀姹傞€?/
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
//		杞疆*/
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
//		鐢熸垚鍏ㄩ浂鐭╅樀*/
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
//		鐢熸垚鍏ㄤ竴鐭╅樀*/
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
//		鐭╅樀鐐逛箻/鐐归櫎*/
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
