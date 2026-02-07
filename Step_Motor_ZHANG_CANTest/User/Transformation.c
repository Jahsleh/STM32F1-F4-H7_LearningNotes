#include "arm_math.h"
#include "stdio.h"
#include "Step_Motor_Control.h"

arm_matrix_instance_f32 rotx,roty,rotz,p_xyz,p_noa;
float32_t _P_xyz[3] = {0,0,0};
float32_t _P_noa[3] = {0,0,0};

float32_t _Rotx[9] = {1,0,0,0,0,0,0,0,0 };
float32_t _Roty[9] = {0,0,0,0,1,0,0,0,0 };
float32_t _Rotz[9] = {0,0,0,0,0,0,0,0,1 };

void Rotx(float angle){
	_Rotx[4] = cos(angle);
	_Rotx[5] = -sin(angle);
	_Rotx[7] = sin(angle);
	_Rotx[8] = cos(angle);
	arm_mat_init_f32(&rotx,3,3,_Rotx);
}
void Roty(float angle){
	_Roty[0] = cos(angle);
	_Roty[2] = sin(angle);
	_Roty[6] = -sin(angle);
	_Roty[8] = cos(angle);
	arm_mat_init_f32(&roty,3,3,_Roty);
}
void Rotz(float angle){
	_Rotz[0] = cos(angle);
	_Rotz[1] = -sin(angle);
	_Rotz[3] = sin(angle);
	_Rotz[4] = cos(angle);
	arm_mat_init_f32(&rotz,3,3,_Rotz);
}
void P_init(){
	/*P_xyz_init*/
	arm_mat_init_f32(&p_xyz,3,1, _P_xyz);
	/*P_noa_init*/
	arm_mat_init_f32(&p_noa,3,1,_P_noa);
}
arm_matrix_instance_f32 SetP(arm_matrix_instance_f32 p,float x,float y,float z){
	p.pData[0] = x;
	p.pData[1] = y;
	p.pData[2] = z;
	return p;
}
void TranformRealize(arm_matrix_instance_f32 rot_x,arm_matrix_instance_f32 rot_y,
		arm_matrix_instance_f32 rot_z,arm_matrix_instance_f32 p_noa,arm_matrix_instance_f32 p_xyz){
	arm_matrix_instance_f32 num1,num2;
	float32_t _num1[9] = {0,0,0,0,0,0,0,0,0,},_num2[9] = {0,0,0,0,0,0,0,0,0,};
	arm_mat_init_f32(&num1,3,3,_num1);
	arm_mat_init_f32(&num2,3,3,_num2);
	arm_mat_mult_f32(&rot_x,&rot_y,&num1);
	arm_mat_mult_f32(&num1,&rot_z,&num2);
	arm_mat_mult_f32(&num2,&p_noa,&p_xyz);
}

int Trans_All(Ang* Angle,Trans_Param* Vector,int Sequence)
{	
	_P_noa[0] = Vector->X_acc;
	_P_noa[1] = Vector->Y_acc;
	_P_noa[2] = Vector->Z_acc;
	P_init();
	switch(Sequence)
	{
		case 123:
		{
			Rotx(Angle->X_angle*0.01745f);
			Roty(Angle->Y_angle*0.01745f);
			Rotz(Angle->Z_angle*0.01745f);
			TranformRealize(rotx,roty,rotz,p_noa,p_xyz);
			break;
		}
		case 321:
		{
			Rotz(Angle->Z_angle*0.01745f);
			Roty(Angle->Y_angle*0.01745f);
			Rotx(Angle->X_angle*0.01745f);
			TranformRealize(rotz,roty,rotx,p_noa,p_xyz);
			break;
		}
		case 312:
		{	
			Rotz(Angle->Z_angle*0.01745f);
			Roty(Angle->Y_angle*0.01745f);
			Rotx(Angle->X_angle*0.01745f);
			TranformRealize(rotz,rotx,roty,p_noa,p_xyz);
			break;
		}
		default:
			return -1;
	}
	Vector->X_acc = _P_xyz[0];
	Vector->Y_acc = _P_xyz[1];
	Vector->Z_acc = _P_xyz[2];
	
	return 0;
}

void RotZ_JiaoZhun(float* x,float* y,float* z,float Yaw)
{
	_P_noa[0] = *x;
	_P_noa[1] = *y;
	_P_noa[2] = *z;
	P_init();	
	Rotz(Yaw*0.01745f);
	arm_mat_mult_f32(&rotz,&p_noa,&p_xyz);
	
	*x = _P_xyz[0];
	*y = _P_xyz[1];
	*z = _P_xyz[2];
}
