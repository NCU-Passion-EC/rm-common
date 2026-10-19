#ifndef  __PID_H
#define  __PID_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"

/* 本模块向外部提供的宏定义 -------------------------------------------------*/

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/

enum PID_MODE
{
	POSITION_PID,
	DELTA_PID,
};

enum Time
{
    LLAST	= 0,//上上一次
    LAST 	= 1,//上一次
    NOW 	= 2,//最新一次
};

typedef struct
{
	uint8_t pid_mode;       	    //PID模式
	
    float Kp;						//PID三参数
    float Ki;
    float Kd;

	float Kf;                  //前馈参数
	
	
    float set;						//目标值
	float last_set;				     //上次目标值
    float get;						//测量值
	float last_get;				     //上次测量值
    float err[3];					//误差	,包含NOW， LAST，LLAST

    float pout;						//p输出
    float iout;						//i输出
    float dout;						//d输出
	float fout;
    float last_dout;				//上一次d输出
	
	//float max_pout;					//比例限幅
	float max_iout;					//积分限幅
	//float max_dout;					//微分限幅
	float max_out;					//输出限幅		
	float max_err;					//最大误差
    float deadband;					//死区 

    float pos_out;					//本次位置式输出
    float delta_out;				//本次增量式输出

} pid_t;

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/

void PID_Param_Init(pid_t *pid, uint8_t mode, float max_out, float max_iout, float Kp, float Ki, float Kd);
float PID_Calc(pid_t* pid, float get, float set);
void PID_Clear(pid_t *pid);
void PID_Improve_Param_Init(pid_t *pid, float max_out, float max_iout, float Kf, float Kp, float Ki, float Kd);
float PID_Improve_Calc(pid_t* pid, float get,float d_get,float set);
#endif
