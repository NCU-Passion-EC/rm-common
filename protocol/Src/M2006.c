/*******************************************************************************
                      版权所有 (C), 2021-,NCUROBOT
 *******************************************************************************
  文 件 名   : M2006.c
  版 本 号   : V1.1
  作    者   : NCUROBOT
  生成日期   : 2018年7月
  最近修改   : 2026.8.24
  修 改 者   : 谢阳
  功能描述   : 主要是2006电机的驱动函数
  函数列表   : 1)M2006_Current_Control      //2006电机电流控制函数
              2)Get_2006Motor_Offset       //获取2006数据并保存到结构体中
              3)Get_2006Motor_Measure      //获取2006电机测量值
						
*******************************************************************************/
/* 包含头文件 ---------------------------------------------------------------*/
#include "M2006.h"
#include "can_port.h"
#include "units.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
 * @brief 2006电机电流控制函数
 * 
 * @param[in] hcan 句柄
 * @param[in] id 电机ID
 * @param[in] iqx 电流值
 * @retval none
 * @attention 电流值范围为[-10000,10000]，单位为mA,输入id : 0x200【电机1-4】 0x1ff【电机5-8】
 */
void M2006_Current_Control(void * hcan, int16_t id,int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4)
{
	uint8_t CAN_TX_DATA[8];
	
	iq1=Limit_Range(iq1,-10000,10000);
	iq2=Limit_Range(iq2,-10000,10000);
	iq3=Limit_Range(iq3,-10000,10000);
	iq4=Limit_Range(iq4,-10000,10000);
	
	CAN_TX_DATA[0] = iq1 >> 8;
	CAN_TX_DATA[1] = iq1;
	CAN_TX_DATA[2] = iq2 >> 8;
	CAN_TX_DATA[3] = iq2;
	CAN_TX_DATA[4] = iq3 >> 8;
	CAN_TX_DATA[5] = iq3;
	CAN_TX_DATA[6] = iq4 >> 8;
	CAN_TX_DATA[7] = iq4;

	RM_Bus_Send(hcan, (uint16_t)id, CAN_TX_DATA);
}

/**
  * @brief        M2006电机扭矩控制（通过C610电调）
  * @param[out]   hcan:CAN句柄
  * @param[in]    canid:CAN标识符，0x200控制ID1~4，0x1FF控制ID5~8
  * @param[in]    tq1~4:电机1~4的输出轴扭矩，单位N·m
  * @retval       none
  * @attention    控制值范围 -10000~10000，对应转矩电流 -10~10A。
  *               最大可指令输出轴扭矩约 1.8 N·m，连续工作建议外部限幅到 ±1 N·m。
*/
void M2006_Torque_Control(void *hcan, uint16_t canid, float tq1, float tq2, float tq3, float tq4)
{
    int16_t iq1, iq2, iq3, iq4;
    uint8_t CAN_TX_DATA[8];

    iq1 = (int16_t)Limit_Range(tq1 / M2006_TQRQUE_CONST_WITHBOX / M2006_CURRENT_MAPPING, -10000, 10000);
    iq2 = (int16_t)Limit_Range(tq2 / M2006_TQRQUE_CONST_WITHBOX / M2006_CURRENT_MAPPING, -10000, 10000);
    iq3 = (int16_t)Limit_Range(tq3 / M2006_TQRQUE_CONST_WITHBOX / M2006_CURRENT_MAPPING, -10000, 10000);
    iq4 = (int16_t)Limit_Range(tq4 / M2006_TQRQUE_CONST_WITHBOX / M2006_CURRENT_MAPPING, -10000, 10000);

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
  * @brief		获取CAN通讯的2006电机的返回值
  * @param[out]	ptr:目标数据的内存地址	
  * @param[in]	CAN_RX_date:保存的来自CAN的数据的数组	         
  * @retval			参数都是转子，而非输出轴	
*/
void M2006_Conversion(M2006_motor_measure_t *ptr,uint8_t CAN_RX_date[])
{
	ptr->msg_cnt ++;					//收到报文计数, 上层用它判断"这一周期有没有新反馈"
	ptr->angle = (uint16_t)(CAN_RX_date[0]<<8 | CAN_RX_date[1]) ;
	ptr->speed_rpm  = (int16_t)(CAN_RX_date[2]<<8 | CAN_RX_date[3]);
	ptr->real_current = (int16_t)(CAN_RX_date[4]<<8 | CAN_RX_date[5]);
	ptr->temperature = CAN_RX_date[6];

    if(!ptr->offset_valid)
	{
		/* 上电第一帧：先记零点并对齐 last_angle，再进入圈数统计。
		 * 否则上电角度落在 4097~8191 时会被误判成倒转一圈，总角度少 8192 个码值。 */
		ptr->offset_angle = ptr->angle;
        ptr->offset_angle_rad = ptr->offset_angle * coder2radian;
		ptr->offset_valid	  = true;
		ptr->last_angle = ptr->angle;
	}
	else
	{
		if((int32_t)ptr->angle - (int32_t)ptr->last_angle > 4096)
			ptr->round_cnt --;
		else if ((int32_t)ptr->angle - (int32_t)ptr->last_angle < -4096)
			ptr->round_cnt ++;
		ptr->last_angle = ptr->angle;
	}

    ptr->speed_rad = ptr->speed_rpm / rpm2radian;
	ptr->total_angle = ptr->round_cnt * 8192 + ptr->angle - ptr->offset_angle;
	ptr->total_angle_rad = ptr->total_angle * coder2radian;

    ptr->output_speed_rad = ptr->speed_rad / M2006_REDUCTION_RATIO;
    ptr->output_total_angle_rad = ptr->total_angle_rad / M2006_REDUCTION_RATIO;

    ptr->torque = ptr->real_current * M2006_CURRENT_MAPPING * M2006_TQRQUE_CONST_WITHOUTBOX;
    ptr->output_torque = ptr->real_current * M2006_CURRENT_MAPPING * M2006_TQRQUE_CONST_WITHBOX;
}
