/*******************************************************************************
                      版权所有 (C), 2021-,NCUROBOT
 *******************************************************************************
  文 件 名   : M3508.c
  版 本 号   : V1.1
  作    者   : 
  生成日期   : 2018年7月
  最近修改   : 2021.1.24
  功能描述   : 	
  函数列表   : 
						
*******************************************************************************/
/* 包含头文件 ----------------------------------------------------------------*/
#include "M3508.h"
#include "can_port.h"
#include "units.h"

/* 内部宏定义 ----------------------------------------------------------------*/
#define Limit_Range(x,min,max) ((x) < (max)? ((x) > (min)? (x):(min)):(max))//限幅
/* 内部自定义数据类型的变量 --------------------------------------------------*/

/* 内部变量 ------------------------------------------------------------------*/

/* 内部函数原型声明 ----------------------------------------------------------*/

/* 函数主体部分 --------------------------------------------------------------*/
/**
  * @brief		M3508电机电流控制
  * @param[out]	hcan:CAN句柄    
  * @param[in]	iq1~4:电机1~4的电流
  * @retval		none
  * @attention  注意参数都是转子而非输出轴的
*/
void M3508_Current_Control( void * hcan, int16_t canid, int16_t iq1, int16_t iq2, int16_t iq3, int16_t iq4)
{
	uint8_t CAN_TX_DATA[8];

	iq1=Limit_Range(iq1,-16384,16384);
	iq2=Limit_Range(iq2,-16384,16384);
	iq3=Limit_Range(iq3,-16384,16384);
	iq4=Limit_Range(iq4,-16384,16384);
	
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
  * @brief		M3508电机扭矩控制
  * @param[out]	hcan:CAN句柄    
  * @param[in]	iq1~4:电机1~4的扭矩
  * @retval		none
  * @attention  注意参数都是转子而非输出轴的，采用的是原装减速箱
*/
void M3508_Torque_Control( void * hcan, int16_t canid, float tq1, float tq2, float tq3, float tq4)
{
	int16_t iq1,iq2,iq3,iq4;
	uint8_t CAN_TX_DATA[8];

	iq1 = (int16_t)Limit_Range(tq1 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq2 = (int16_t)Limit_Range(tq2 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq3 = (int16_t)Limit_Range(tq3 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);
	iq4 = (int16_t)Limit_Range(tq4 / M3508_TQRQUE_CONST_WITHBOX / M3508_CURRENT_MAPPING,-16384,16384);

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
  * @brief		获取CAN通讯的3508电机的返回值
  * @param[out]	ptr:目标数据的内存地址	
  * @param[in]	CAN_RX_date:保存的来自CAN的数据的数组	         
  * @retval		注意参数都是转子而非输出轴		
*/
void M3508_Conversion(M3508_motor_measure_t *ptr,uint8_t CAN_RX_date[])
{	
	ptr->msg_cnt ++;					//收到报文计数, 上层用它判断"这一周期有没有新反馈"
	ptr->angle = (uint16_t)(CAN_RX_date[0]<<8 | CAN_RX_date[1]) ;
	ptr->speed_rpm  = (int16_t)(CAN_RX_date[2]<<8 | CAN_RX_date[3]);
	ptr->real_current = (int16_t)(CAN_RX_date[4]<<8 | CAN_RX_date[5]);
	ptr->temperature = CAN_RX_date[6];

    if(!ptr->offset_valid)
	{
		/* 上电第一帧：直接以当前角度为零点，同时把 last_angle 对齐到它。
		 * 顺序很重要——先记零点，再进入圈数统计。否则若上电角度落在 4097~8191，
		 * 下面那句 angle - last_angle(初值 0) 会被误判成"倒转了一圈"，
		 * round_cnt 直接变 -1，总角度凭空少 8192 个码值。 */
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

    ptr->output_speed_rad = ptr->speed_rad / M3508_REDUCTION_RATIO;
    ptr->output_total_angle_rad = ptr->total_angle_rad / M3508_REDUCTION_RATIO;

    ptr->torque = ptr->real_current * M3508_CURRENT_MAPPING * M3508_TQRQUE_CONST_WITHOUTBOX;
    ptr->output_torque = ptr->real_current * M3508_CURRENT_MAPPING * M3508_TQRQUE_CONST_WITHBOX;
}
