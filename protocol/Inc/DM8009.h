#ifndef __DM8009P_H__
#define __DM8009P_H__

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"

typedef struct{
    uint8_t ID;         //电机ID，取CAN_ID的低8位(即Master ID)
    uint8_t Error;      //故障码：1——正常，8——超压，9——欠压，A——过电流，B——MOS 过温，C——电机线圈过温，D——通讯丢失，E——过载
    float Pos;          //表示电机的位置, 单位rad (-PI~PI)
    float Vel;          //表示电机的速度, 单位rad每秒
    float Tor;          //表示电机的扭矩，单位NM
    float Tmos;         //表示驱动上 MOS 的平均温度，单位℃
    float Tcoil;        //表示电机内部线圈的平均温度，单位℃

    float Pos_Last;     //表示电机的上次位置
    float Pos_Total;    //上电后电机相对零点所转动过的总角度

    int32_t cnt;        //转圈计数

}DM8009_Pack_t;

/* 本模块向外部提供的变量声明 -----------------------------------------------*/

/* 本模块向外部提供的自定义数据类型变量声明 ---------------------------------*/

/* 本模块向外部提供的接口函数原型声明 ---------------------------------------*/
int DM8009_MIT_Control(void *hcan, uint16_t ID, float pos, float vel, float kp, float kd, float tor);
void DM8009_Torque_Control(void *hcan, uint16_t ID, float Torque);
void DM8009_Torque_Damp_Control(void *hcan, uint16_t ID, float Torque, float Damp);
void DM8009_SetZeroPosition(void *hcan, uint16_t ID);
void DM8009_Enable(void *hcan, uint16_t ID);
void DM8009_Disable(void *hcan, uint16_t ID);
void DM8009_ClearError(void *hcan, uint16_t ID);
void DM8009_Conversion(DM8009_Pack_t *Pack, uint8_t data[8]);

#endif
