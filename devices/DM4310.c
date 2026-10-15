/*******************************************************************************
                      版权所有 (C), 2024-NCUROBOT
 *******************************************************************************
  文 件 名   : jointMotor_control.c
  版 本 号   : V1.0
  作    者   : 胡俊杰
  生成日期   : 2024.9.20
  修 改 者   : 谢阳
  最近修改   : 2026.8.24
  功能描述   : 达妙电机系列电机的控制函数(暂时只包含MIT模式,因为用不到位置和速度控制模式)
                包括:DM-J4310P-2EC\DM-J4310P-2EC-2、DM-J4340-2EC、DM-8009P-2EC（主要是关节电机，所以一般限制角度值-3.14~3.14)
  函数列表   : 1)float_to_uint: 浮点数转换为无符号整数函数
              2)uint_to_float: 无符号整数转换为浮点数函数
              3)DM_MIT_Control: MIT模式控制函数
              4)DM_Torque_Control: 扭矩模式控制函数
              5)DM_Torque_Damp_Control: 扭矩阻尼模式控制函数
              6)DM_ControlCmd: 控制命令函数
              7)DM_SetZeroPosition: 设置零位置函数
              8)DM_Enable: 使能函数
              9)DM_Disable: 失能函数
              10)DM_ClearError: 清除错误函数
              11)DM_Conversion: DM电机解包
*******************************************************************************/
/*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "DM4310.h"
#include "can_port.h"
#include "units.h"
/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅

//宏定义，根据不同指令设置电机操作  1)使能电机   2)失能电机   3)设置零点   4) 清除错误
#define CMD_MOTOR_ENABLE        1
#define CMD_MOTOR_DISABLE       2
#define CMD_MOTOR_SET_ZERO      3
#define CMD_MOTOR_CLEAR_ERROR   4

//宏定义 + 控制帧ID，修改电机的控制模式 1)MIT模式   2)位置速度模式   3)速度模式   4)力位混控模式
#define MIT_MODE                0x000
#define POS_SPEED_MODE          0x100
#define SPEED_MODE              0x200
#define FORCE_POS_MODE          0x300

#define P_MIN -PI   //这里限制位置范围[-180°，180°]
#define P_MAX PI
#define V_MIN -30.0f        //这里的单位是rad/s,说明书上的最大值是100rad/s
#define V_MAX 30.0f
#define KP_MIN 0.0f
#define KP_MAX 500.0f       //这里限制到500
#define KD_MIN 0.0f
#define KD_MAX 5.0f
#define T_MIN -10.0f
#define T_MAX 10.0f

/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/

//===================================================================================================================//
/**********************************************浮点数与无符号整数间的转换***********************************************/
//===================================================================================================================//

/**
************************************************************************
* @brief:      	float_to_uint: 浮点数转换为无符号整数函数
* @param[in]:   x_float:	待转换的浮点数
* @param[in]:   x_min:		范围最小值
* @param[in]:   x_max:		范围最大值
* @param[in]:   bits: 		目标无符号整数的位数
* @retval:     	无符号整数结果
* @details:    	将给定的浮点数 x 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个指定位数的无符号整数
************************************************************************
**/
static uint16_t float_to_uint(float x, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;

    return (uint16_t) ((x-offset)*((float)((1<<bits)-1))/span);
}

/**
************************************************************************
* @brief:      	uint_to_float: 无符号整数转换为浮点数函数
* @param[in]:   x_int: 待转换的无符号整数
* @param[in]:   x_min: 范围最小值
* @param[in]:   x_max: 范围最大值
* @param[in]:   bits:  无符号整数的位数
* @retval:     	浮点数结果
* @details:    	将给定的无符号整数 x_int 在指定范围 [x_min, x_max] 内进行线性映射，映射结果为一个浮点数
************************************************************************
**/
static float uint_to_float(int x_int, float x_min, float x_max, uint8_t bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

//===================================================================================================================//
/********************************************达喵电机控制函数(CAN发送数据)**********************************************/
//===================================================================================================================//

/**
  * @brief		MIT模式下的电机控制函数
  * @param[out]	none
  * @param[in]: ID:	    电机CAN ID，指定目标电机
  * @param[in]: pos:	位置给定值
  * @param[in]: vel:	速度给定值
  * @param[in]: kp:		位置比例系数
  * @param[in]: kd:		位置微分系数
  * @param[in]: tor:	转矩给定值
  * @retval		0 成功, 非 0 失败
  * @attention  可以粗略理解为电机最终输出力矩tor_out = tor + kp*(pos - pos_now) + kd*(vel - vel_now)
				注意这里的参数输入的就直接是输出轴的参数,且只有在mode为ColsedLoop(闭环伺服控制)时，后5个参数才有作用
*/
int DM4310_MIT_Control(void *hcan, uint16_t ID, float pos, float vel, float kp, float kd, float tor)
{
	uint8_t data[8];
	//输入参数限幅
	pos=Limit_Range(pos,P_MIN,P_MAX);                           //
	vel=Limit_Range(vel,V_MIN,V_MAX);
	kp=Limit_Range(kp,KP_MIN,KP_MAX);
	kd=Limit_Range(kd,KD_MIN,KD_MAX);
	tor=Limit_Range(tor,T_MIN,T_MAX);


    uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;

	pos_tmp = float_to_uint(pos,  P_MIN,  P_MAX,  16);              //位置 (-3.14~3.14) rad float
    vel_tmp = float_to_uint(vel,  V_MIN,  V_MAX,  12);              //速度 (-30.0~30.0) rad/s     float
	kp_tmp  = float_to_uint(kp,   KP_MIN, KP_MAX, 12);              //位置比例系数 (0.0~500.0)     float
	kd_tmp  = float_to_uint(kd,   KD_MIN, KD_MAX, 12);              //位置微分系数 (0~5.0)         float
    tor_tmp = float_to_uint(tor,  T_MIN,  T_MAX,  12);              //转矩 (-10.0~10.0)    N*m    float

	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] =  ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;

	return RM_Bus_Send(hcan, ID, data);
}
/********************************************电机控制通信衍生函数*******************************************************/
/**
  * @brief          DM电机力控
  * @param[out]     none
  * @param[in]      ID：电机ID Torque：扭矩
  * @retval         none
  * @attention      扭矩会被限制在MAX_DM4310P_TORQUE内
*/
void DM4310_Torque_Control(void *hcan, uint16_t ID, float Torque)
{
	DM4310_MIT_Control(hcan,ID,0.0f,0.0f,0.0f,0.0f,Torque);
}
/**
  * @brief          DM电机力,阻尼控制
  * @param[out]     none
  * @param[in]      ID：电机ID Torque：扭矩  Damp：阻尼
  * @retval         none
  * @attention      扭矩会被限制在MAX_DM4310P_TORQUE内
*/
void DM4310_Torque_Damp_Control(void *hcan, uint16_t ID, float Torque, float Damp)
{
	DM4310_MIT_Control(hcan,ID,0.0f,0.0f,0.0f,Damp,Torque);
}

//===================================================================================================================//
/**********************************************达喵电机控制相关的指令系统***********************************************/
//===================================================================================================================//

/**
 * @brief          DM电机控制命令
 * @param[in]      cmd：命令
 * @param[in]      ID：电机ID
 * @retval         none
 * @attention      cmd参数只能取以下值：
 *                  1)CMD_MOTOR_ENABLE       控制电机(相当于使能)
 *                  2)CMD_MOTOR_DISABLE      失能
 *                  3)CMD_MOTOR_SET_ZERO     设置当前位置为零点
 *                  4)CMD_MOTOR_CLEAR_ERROR  清除错误标志位
 */
void DM4310_ControlCmd(void *hcan, uint8_t cmd, uint16_t ID)
{
    uint8_t buf[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00};
    switch(cmd)
    {
        case CMD_MOTOR_ENABLE:
            buf[7] = 0xFC;
        break;
        case CMD_MOTOR_DISABLE :
            buf[7] = 0xFD;
        break;
        case CMD_MOTOR_SET_ZERO:
            buf[7] = 0xFE;
        break;
        case CMD_MOTOR_CLEAR_ERROR:
            buf[7] = 0xFB;
        break;
        default:
        return; /* 直接退出函数 */
    }
	RM_Bus_Send(hcan, ID, buf);
}
/*************************************************电机控制命令衍生函数**************************************************/
//设置零点
void DM4310_SetZeroPosition(void *hcan, uint16_t ID)
{
	DM4310_ControlCmd(hcan,CMD_MOTOR_SET_ZERO,ID);
}

//电机使能
void DM4310_Enable(void *hcan, uint16_t ID)
{
	DM4310_ControlCmd(hcan,CMD_MOTOR_ENABLE,ID);
}

//电机失能
void DM4310_Disable(void *hcan, uint16_t ID)
{
	DM4310_ControlCmd(hcan,CMD_MOTOR_DISABLE,ID);
}

//电机清除错误
void DM4310_ClearError(void *hcan, uint16_t ID)
{
	DM4310_ControlCmd(hcan,CMD_MOTOR_CLEAR_ERROR,ID);
}

//===================================================================================================================//
/**********************************************达喵电机反馈数据解包并存储***********************************************/
//===================================================================================================================//
/**
  * @brief          DM电机解包
  * @param[out]     Pack：指向DM4310P_Pack_t结构的指针，包含电机相关信息
  * @param[out]     data：指向包含反馈数据的数组指针
  * @param[in]      none
  * @retval         none
*/
void DM4310_Conversion(DM4310_Pack_t* Pack, uint8_t data[8])
{
    Pack->ID    = data[0]&0x0F;
    Pack->Error = data[0]>>4;

	int p_int = (data[1]<<8)|data[2];
	int v_int = (data[3]<<4)|(data[4]>>4);
	int t_int = ((data[4]&0xF)<<8)|data[5];
	Pack->Tmos  = (float)(data[6]);
	Pack->Tcoil = (float)(data[7]);

	Pack->Pos = uint_to_float(p_int, P_MIN, P_MAX, 16);
	Pack->Vel = uint_to_float(v_int, V_MIN, V_MAX, 12);
	Pack->Tor = uint_to_float(t_int, T_MIN, T_MAX, 12);

	if( Pack->Pos-Pack->Pos_Last < -PI)
	{
		Pack->cnt++;
	}
	else if(Pack->Pos-Pack->Pos_Last > PI)
	{
		Pack->cnt--;
	}
 	Pack->Pos_Last=Pack->Pos;
	Pack->Pos_Total=Pack->Pos + Pack->cnt*2*PI;
}
