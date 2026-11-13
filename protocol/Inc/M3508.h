#ifndef __M3508_H
#define __M3508_H
/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
/* 本模块向外部提供的宏定义 -------------------------------------------------*/
#define M3508_REDUCTION_RATIO (3591.0f/187.0f)			// 原装减速箱减速比
#define M3508_CURRENT_MAPPING (20.0f / 16384.0f)		// 电流映射系数，单位A/bit
#define M3508_TQRQUE_CONST_WITHBOX 		0.3f			// 带减速箱电机转矩常数，单位N.m/A
#define M3508_TQRQUE_CONST_WITHOUTBOX	0.02f			// 无减速箱电机转矩常数，单位N.m/A
#define M3508_MAX_TORQUE                (M3508_TQRQUE_CONST_WITHBOX * 20.0f) // 6.0 N·m

/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct{
	int16_t 		speed_rpm;		                //转子转速
	int16_t  		real_current; 	                //实际转矩电流
	uint8_t  		temperature;	                //电机温度
	uint16_t 		angle;			                //转子机械角度abs angle range:[0,8191]
	uint16_t 		last_angle;		                //上一次转子机械角度
	uint16_t		offset_angle;	                //电机上电转子初始机械角度
	int32_t			round_cnt;		                //电机转子转动圈数
	int32_t			total_angle;	                //电机总转动圈数，编码器单位
	uint8_t			msg_cnt;	                    //收到报文计数, 每帧自增, 用于掉线保护

	float			torque;							//转子扭矩
	float			output_torque;					//输出轴扭矩
	float           total_angle_rad ;               //总角度，单位rad
	float           speed_rad;                      //转速，单位rad/s
	float           output_total_angle_rad ;        //输出轴总角度，单位rad
	float           output_speed_rad;               //输出轴转速，单位rad/s
	float 			offset_angle_rad;				//上电角度，rad
	bool			offset_valid;					//是否已记录上电角度
	
}M3508_motor_measure_t;

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void M3508_Current_Control(void * hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4);
void M3508_Torque_Control(void * hcan, int16_t canid, float tq1, float tq2, float tq3, float tq4);
void M3508_Conversion(M3508_motor_measure_t *ptr,uint8_t CAN_RX_date[]);
#endif
