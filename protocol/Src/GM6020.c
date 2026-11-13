/*******************************************************************************
                      版权所有 (C), 2021-,NCUROBOT
 *******************************************************************************
  文 件 名   : GM6020.c
  版 本 号   : V1.1
  作    者   : 胡俊杰
  生成日期   : 2025年
  最近修改   : 2026.8.24
  修 改 者   : 谢阳
  功能描述   : GM6020电机驱动
  函数列表   : 1)GM6020_Torque_Control  // 电机扭矩控制
              2)GM6020_Current_Control  // 电机电流控制
              3)Get_GM6020Motor_Measure  // 获取电机状态

*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "GM6020.h"
#include "can_port.h"
#include "units.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x, min, max) ((x) < (max) ? ((x) > (min) ? (x) : (min)) : (max)) // 限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
 * @brief       GM6020电机扭矩控制
 * @param[out]  hcan:CAN句柄
 * @param[in]   canid:CAN标识符，0x1FF或0x2FF
 * @param[in]   tq1~4:电机1~4的扭矩，单位N·m
 * @retval      none
 * @attention   使用前确保电机固件已升级并开启电流环；旧固件只支持电压环。
 *              最大扭矩约 2.223 N·m。
 */
void GM6020_Torque_Control(void *hcan, uint16_t canid, float tq1, float tq2, float tq3, float tq4)
{
    int16_t iq1, iq2, iq3, iq4;
    uint8_t CAN_TX_DATA[8];

    iq1 = (int16_t)Limit_Range(tq1 / GM6020_TORQUE_CONST / GM6020_CURRENT_MAPPING, -16384, 16384);
    iq2 = (int16_t)Limit_Range(tq2 / GM6020_TORQUE_CONST / GM6020_CURRENT_MAPPING, -16384, 16384);
    iq3 = (int16_t)Limit_Range(tq3 / GM6020_TORQUE_CONST / GM6020_CURRENT_MAPPING, -16384, 16384);
    iq4 = (int16_t)Limit_Range(tq4 / GM6020_TORQUE_CONST / GM6020_CURRENT_MAPPING, -16384, 16384);

    CAN_TX_DATA[0] = iq1 >> 8;
    CAN_TX_DATA[1] = iq1;
    CAN_TX_DATA[2] = iq2 >> 8;
    CAN_TX_DATA[3] = iq2;
    CAN_TX_DATA[4] = iq3 >> 8;
    CAN_TX_DATA[5] = iq3;
    CAN_TX_DATA[6] = iq4 >> 8;
    CAN_TX_DATA[7] = iq4;

    RM_Bus_Send(hcan, canid, CAN_TX_DATA);
}

/**
 * @brief		GM6020电机电流控制
 * @param[out]	hcan:CAN句柄
 * @param[in]	iq1~4:电机1~4的电流
 * @retval		none
 * @attention  注意使用前要确保电机固件已经升级并开启电流环，旧固件只支持电压环使用本函数动都不会动。本电机最大电流约16.384A
 */
void GM6020_Current_Control(void *hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4)
{
    uint8_t CAN_TX_DATA[8];

    // 电流限幅
    iq1 = Limit_Range(iq1, -16384, 16384);
    iq2 = Limit_Range(iq2, -16384, 16384);
    iq3 = Limit_Range(iq3, -16384, 16384);
    iq4 = Limit_Range(iq4, -16384, 16384);

    CAN_TX_DATA[0] = iq1 >> 8;
    CAN_TX_DATA[1] = iq1;
    CAN_TX_DATA[2] = iq2 >> 8;
    CAN_TX_DATA[3] = iq2;
    CAN_TX_DATA[4] = iq3 >> 8;
    CAN_TX_DATA[5] = iq3;
    CAN_TX_DATA[6] = iq4 >> 8;
    CAN_TX_DATA[7] = iq4;

    RM_Bus_Send(hcan, (uint16_t)canid, CAN_TX_DATA);
}

/**
 * @brief		获取GM6020电机的返回值
 * @param[out]	ptr:目标数据的内存地址
 * @param[in]	CAN_RX_date:保存的来自CAN的数据的数组
 * @retval	    none
 * @attention  none
 */
void GM6020_Conversion(GM6020_motor_measure_t *ptr, uint8_t CAN_RX_date[])
{
    ptr->msg_cnt ++;
    ptr->last_angle = ptr->angle;
    ptr->angle = (uint16_t)(CAN_RX_date[0] << 8 | CAN_RX_date[1]);
    ptr->speed_rpm = (int16_t)(CAN_RX_date[2] << 8 | CAN_RX_date[3]);
    ptr->real_current = (int16_t)(CAN_RX_date[4] << 8 | CAN_RX_date[5]);
    ptr->temperature = CAN_RX_date[6];

    if (ptr->msg_cnt < 10)  // 上电后计数，保证稳定
        ptr->msg_cnt++;
    else
    {
        if (ptr->angle - ptr->last_angle > 4096)
            ptr->round_cnt--;
        else if (ptr->angle - ptr->last_angle < -4096)
            ptr->round_cnt++;
    }
	
	if(!ptr->offset_valid)
	{
		ptr->offset_angle = ptr->angle;
		ptr->offset_valid	  = true;
	}
    ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle - ptr->offset_angle;

    ptr->total_angle_rad = ptr->total_angle * coder2radian;
    ptr->speed_rad = ptr->speed_rpm / rpm2radian;
    ptr->torque = ptr->real_current * GM6020_CURRENT_MAPPING * GM6020_TORQUE_CONST;
}
