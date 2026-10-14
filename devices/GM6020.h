#ifndef __GM6020_H
#define __GM6020_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
/* 本模块向内部提供的宏定义 -------------------------------------------------*/
#define GM6020_CURRENT_MAPPING          (3.0f / 16384.0f)    // A/bit
#define GM6020_TORQUE_CONST             0.741f               // N·m/A
#define GM6020_MAX_TORQUE               (GM6020_TORQUE_CONST * 3.0f) // 2.223 N·m

#define YAW_MOTOR_MASTERID	0x205

//单位转换宏定义
#define radian2coder 			(double)1303.7972 		//弧度到编码器 radian2coder = 8192/2*pi
#define angle2coder 			(double)22.75555		//角度到编码器 angle2coder  = 8192/360
#define coder2radian            (double)0.00076699		//编码器到弧度 coder2radian = 2*pi/8192
#define coder2angle				(double)0.04394531		//编码器到角度 coder2angle  = 360/8192
#define angle2radian            (double)0.01745329      //角度到弧度   angle2radian = 2*pi/360
#define radian2angle            (double)57.2957795      //弧度到角度   radian2angle = 360/2*pi]
#define rpm2radian              (double)9.54929659      //rpm到弧度   rpm2radian = 60/2*pi   【这是用的是倒数，所以要用该宏定义去除转速: speed_rad = speed_rpm / rpm2radian】
/* 本模块向外部提供的结构体/枚举定义 ----------------------------------------*/
typedef struct{
	int16_t 		speed_rpm;		                //转子转速
	int16_t  		real_current; 	                //实际转矩电流
	int16_t  		given_current;	                //给定转矩电流
	uint8_t  		temperature;	                //电机温度
	uint16_t 		angle;			                //转子机械角度abs angle range:[0,8191]
	uint16_t 		last_angle;		                //上一次转子机械角度
	uint16_t		offset_angle;	                //电机上电转子初始机械角度
	int32_t			round_cnt;		                //电机转子转动圈数
	int32_t			total_angle;	                //电机总转动圈数，编码器单位
	int32_t			msg_cnt;		                //CAN接收数据次数（用于获取电机转子初始角度）
	uint8_t			rx_cnt;	                        //收到报文计数, 每帧自增, 用于掉线保护(别和上面的 msg_cnt 混了)

	float           total_angle_rad ;               //总角度，单位rad
	float           speed_rad;                      //转速，单位rad/s
	bool			offset_valid;				//是否已记录上电角度
}GM6020_motor_measure_t;
/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/
extern GM6020_motor_measure_t Yaw_Motor;
/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
void GM6020_Current_Control(void *hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4);
void GM6020_Torque_Control(void *hcan, uint16_t canid, float tq1, float tq2, float tq3, float tq4);
void GM6020_Conversion(GM6020_motor_measure_t *ptr,uint8_t CAN_RX_date[]);

#endif
