 /* =================================================================================
File name:       PI.H 
===================================================================================*/

#include "IQmathLib.h"
#ifndef __PI_H__
#define __PI_H__

typedef struct {  _iq  Ref;   			// Input: reference set-point  输入: 参考设定点
				  _iq  Fbk;   			// Input: feedback   输入: 反馈
				  _iq  Out;   			// Output: controller output    输出: 控制器输出
				  _iq  Kp;				// Parameter: proportional loop gain     参数: 比例环路增益
				  _iq  Ki;			    // Parameter: integral gain      参数: 积分增益
				  _iq  Umax;			// Parameter: upper saturation limit      参数: 饱和度上限
				  _iq  Umin;			// Parameter: lower saturation limit      参数: 饱和度下限
				  _iq  up;				// Data: proportional term      数据: 比例项
				  _iq  ui;				// Data: integral term      数据: 整数项
				  _iq  v1;				// Data: pre-saturated controller output     数据: 预饱和控制器输出
				  _iq  i1;				// Data: integrator storage: ui(k-1)       数据: 集成器存储: ui (k-1)
				  _iq  w1;				// Data: saturation record: [u(k-1) - v(k-1)]      数据: 饱和记录: [ u (k-1)-v (k-1)]
				} PI_CONTROLLER;


/*-----------------------------------------------------------------------------
Default initalisation values for the PI_GRANDO objects     Pi_grando 对象的默认 initalisation 值
-----------------------------------------------------------------------------*/                     

#define PI_CONTROLLER_DEFAULTS {		\
						   0, 			\
                           0, 			\
						   0, 			\
                           _IQ(1.0),	\
                           _IQ(0.0),	\
                           _IQ(1.0),	\
                           _IQ(-1.0), 	\
                           _IQ(0.0),	\
                           _IQ(0.0), 	\
                           _IQ(0.0),	\
                           _IQ(0.0),	\
                           _IQ(1.0) 	\
              			  }

/*------------------------------------------------------------------------------
	PI_GRANDO Macro Definition    宏定义
------------------------------------------------------------------------------*/

#define PI_MACRO(v)												\
																\
	/* proportional term   比例项 */ 									\
	v.up = _IQmpy(v.Kp, (v.Ref - v.Fbk));						\
																\
	/* integral term    积分项*/ 										\
	v.ui = (v.Out == v.v1)?(_IQmpy(v.Ki, v.up)+ v.i1) : v.i1;	\
	v.i1 = v.ui;												\
																\
	/* control output   控制器输出*/ 										\
	v.v1 = v.up + v.ui;											\
	v.Out= _IQsat(v.v1, v.Umax, v.Umin);						\
	//v.w1 = (v.Out == v.v1) ? _IQ(1.0) : _IQ(0.0);				\

// ***********************************************************************************
//   This macro works with angles as inputs, hence error is rolled within -pi to +pi    这个宏使用角度作为输入，因此错误被压缩到 -pi 到 + pi 之间
// ***********************************************************************************
#define PI_POS_MACRO(v)										    \
	/* proportional term    比例项*/ 									\
	v.up = v.Ref - v.Fbk;										\
	if (v.up >= _IQ(0.5))  										\
	  v.up -= _IQ(1.0); 			/* roll in the error */	    \
	else if (v.up <= _IQ(-0.5))  								\
	  v.up += _IQ(1.0); 	        /* roll in the error */	    \
																\
	/* integral term    积分项*/ 										\
	v.up = _IQmpy(v.Kp, v.up);									\
	v.ui = (v.Out == v.v1)?(_IQmpy(v.Ki, v.up)+ v.i1) : v.i1;	\
	v.i1 = v.ui;												\
																\
	/* control output   控制器输出*/ 										\
	v.v1 = v.up + v.ui;								            \
	v.Out= _IQsat(v.v1, v.Umax, v.Umin);						\
	//v.w1 = (v.Out == v.v1) ? _IQ(1.0) : _IQ(0.0);				\


#endif // __PI_H__

