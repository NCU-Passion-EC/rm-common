#ifndef __CAN_PORT_H
#define __CAN_PORT_H

/* 包含头文件 ---------------------------------------------------------------*/
#include "stdint.h"

/* 统一总线发送接口 ----------------------------------------------------------
 * 由机器仓按所用外设实现: F4(CAN) 或 H7(FDCAN) 各写一份
 * handle: CAN_HandleTypeDef* 或 FDCAN_HandleTypeDef*, 以 void* 解耦
 * std_id: 标准帧标识符
 * data  : 8 字节数据
 * 返回  : 0 表示成功, 非 0 表示失败
 */
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8]);

#endif
