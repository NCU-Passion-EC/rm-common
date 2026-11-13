#ifndef __M2006_H
#define __M2006_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
/* 本模块向内部提供的宏定义 -------------------------------------------------*/
#define M2006_REDUCTION_RATIO           (36.1f)                     // 原装减速箱减速比
#define M2006_CURRENT_MAPPING           (10.0f / 10000.0f)          // 电流映射系数，单位A/bit（C610：10000对应10A）
#define M2006_TQRQUE_CONST_WITHBOX      0.18f                       // 带减速箱输出轴转矩常数，单位N·m/A
#define M2006_TQRQUE_CONST_WITHOUTBOX   (0.18f / M2006_REDUCTION_RATIO) // 转子转矩常数，单位N·m/A（近似）
#define M2006_MAX_TORQUE                (M2006_TQRQUE_CONST_WITHBOX * 10.0f) // 1.8 N·m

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
	uint8_t			msg_cnt;	                    //收到报文计数, 每帧自增, 用于掉线保护(和 M3508 一致)

	float			torque;							//转子扭矩
	float			output_torque;					//输出轴扭矩
	float           total_angle_rad ;               //总角度，单位rad
	float           speed_rad;                      //转速，单位rad/s
	float           output_total_angle_rad ;        //输出轴总角度，单位rad
	float           output_speed_rad;               //输出轴转速，单位rad/s
	float 			offset_angle_rad;				//上电角度，rad
	bool			offset_valid;					//是否已记录上电角度
}M2006_motor_measure_t;
/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void M2006_Conversion(M2006_motor_measure_t *ptr,uint8_t CAN_RX_date[]);
void M2006_Current_Control(void *hcan,int16_t id,int16_t iq1,int16_t iq2,int16_t iq3,int16_t iq4);
void M2006_Torque_Control(void *hcan, uint16_t canid, float tq1, float tq2, float tq3, float tq4);

#endif
