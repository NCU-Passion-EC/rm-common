#include "pid.h"
#include "stddef.h"
#include "math.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define ABS(x) ((x) > 0 ? (x) : -(x))
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/


/*
** Descriptions: 一阶低通滤波
** Input: 
** Output: 滤波结果
*/
float LPF_1st(float oldData, float newData, float lpf_factor)
{
	return oldData * (1 - lpf_factor) + newData * lpf_factor;
}


/*
** Descriptions: 绝对限制
** Input: 
** Output: 限制结果
*/
void Abs_limit(float *num, float Limit)
{
    if (*num > Limit)
    {
        *num = Limit;
    }
    else if (*num < -Limit)
    {
        *num = -Limit;
    }
}

/**
  * @brief			PID结构体参数初始化
  * @param[out]		*pid: PID结构数据指针
  * @param[in]		mode: PID模式
					max_out: PID最大输出
					max_iout：PID最大积分输出，即积分限幅
					Kp,Ki,Kd：P、I、D三个参数初始化
  * @retval			none	
*/
void PID_Param_Init(pid_t *pid, uint8_t mode, float max_out, float max_iout, float Kp, float Ki, float Kd)
{   
	if (pid == NULL)
    {
        return;
    }
    pid->max_iout = max_iout;
    pid->max_out = max_out;
    pid->pid_mode = mode;
    
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

/**
  * @brief			PID计算
  * @param[out]		*pid: PID结构数据指针
  * @param[in]		get: 反馈数据    set: 设定值
  * @retval			pid输出
*/                
float PID_Calc(pid_t* pid, float get, float set)
{
	if (pid == NULL)
    {
        return 0.0f;
    }
	
    pid->get = get;
    pid->set = set;
    pid->err[NOW] = set - get;
		
    if (pid->max_err != 0 && fabs(pid->err[NOW]) > pid->max_err)
		return 0;
	if (pid->deadband != 0 && fabs(pid->err[NOW]) < pid->deadband)
		return 0;
    
    if(pid->pid_mode == POSITION_PID) //位置式
    {
        pid->pout = pid->Kp * pid->err[NOW];
        pid->iout += pid->Ki * pid->err[NOW];
        pid->dout = pid->Kd * (pid->err[NOW] - pid->err[LAST] );			  
		pid->dout = LPF_1st(pid->last_dout,pid->dout,0.6);
	    pid->last_dout = pid->dout;
			
        Abs_limit(&(pid->iout), pid->max_iout);
        pid->pos_out = pid->pout + pid->iout + pid->dout;
        Abs_limit(&(pid->pos_out), pid->max_out);

    }
    else if(pid->pid_mode == DELTA_PID)//增量式
    {
        pid->pout = pid->Kp * (pid->err[NOW] - pid->err[LAST]);
        pid->iout = pid->Ki * pid->err[NOW];
        pid->dout = pid->Kd * (pid->err[NOW] - 2*pid->err[LAST] + pid->err[LLAST]);
		pid->dout = LPF_1st(pid->last_dout,pid->dout,0.6);
		pid->last_dout = pid->dout;
        
        Abs_limit(&(pid->iout), pid->max_iout);
        pid->delta_out += pid->pout + pid->iout + pid->dout;
        Abs_limit(&(pid->delta_out), pid->max_out);
    }
	 
    pid->err[LLAST] = pid->err[LAST];   
    pid->err[LAST] = pid->err[NOW];     
		
    return pid->pid_mode==POSITION_PID ? pid->pos_out : pid->delta_out;
	
}

/**
  * @brief          pid 输出清除
  * @param[out]     pid: PID结构数据指针
  * @param[in]      none
  * @retval         none
  */
void PID_Clear(pid_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->err[LLAST] = pid->err[LAST] = pid->err[NOW] = 0.0f;
		
	if(pid->pid_mode == POSITION_PID)
	{
		pid->pout = pid->iout = pid->dout = pid->last_dout = 0.0f;
		pid->pos_out  = 0.0f;
	}
	else
	{
		pid->pout = pid->iout = pid->dout = 0.0f;
		pid->delta_out = 0.0f;		
	}		
}



/**
  * @brief			PID结构体参数初始化
  * @param[out]		*pid: PID结构数据指针
  * @param[in]		mode: PID模式
					max_out: PID最大输出
					max_iout：PID最大积分输出，即积分限幅
					Kp,Ki,Kd：P、I、D三个参数初始化
  * @retval			none	
*/
void PID_Improve_Param_Init(pid_t *pid, float max_out, float max_iout, float Kf, float Kp, float Ki, float Kd)
{   
	if (pid == NULL)
    {
        return;
    }
    pid->max_iout = max_iout;
    pid->max_out = max_out;
    
	pid->Kf = Kf;
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
	
}

/**
  * @brief			PID计算
  * @param[out]		*pid: PID结构数据指针
  * @param[in]		get: 反馈数据    set: 设定值
  * @retval			pid输出
*/                
float PID_Improve_Calc(pid_t* pid, float get,float d_get,float set)
{
	if (pid == NULL)
    {
        return 0.0f;
    }
    pid->get = get;
	pid->last_set = pid->set;
    pid->set = set;
    pid->err[NOW] = set - get;
		
	pid->fout =  pid->Kf*( pid->set -  pid->last_set);//前馈
    pid->pout = pid->Kp * pid->err[NOW];
    pid->iout += pid->Ki * pid->err[NOW];
    pid->dout = - pid->Kd * d_get;			
			
    Abs_limit(&(pid->iout), pid->max_iout);//积分限幅
    pid->pos_out = pid->pout + pid->iout + pid->dout + pid->fout;
    Abs_limit(&(pid->pos_out), pid->max_out);//输出限幅

    return pid->pos_out ;
	
}

