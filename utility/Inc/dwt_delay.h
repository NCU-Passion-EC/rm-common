/**
 ******************************************************************************
 * @file	dwt_delay.h
 * @author  Wang Hongxi
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef DWT_DELAY_H
#define DWT_DELAY_H

#include "stdint.h"

typedef struct
{
    uint32_t s;
    uint16_t ms;
    uint16_t us;
} DWT_Time_t;

/**
 * @brief  初始化 DWT 周期计数器
 * @param  cpu_freq_hz 内核时钟频率(Hz)，主仓传 SystemCoreClock 或 HAL_RCC_GetHCLKFreq()；
 *                     传 0 时退回 CMSIS 的 SystemCoreClock 变量
 * @note   时钟由调用方注入，本文件因此不需要包含任何芯片头文件，
 *         主机侧也能用固定频率做数值测试
 */
void DWT_Init(uint32_t cpu_freq_hz);
float DWT_GetDeltaT(uint32_t *cnt_last);
double DWT_GetDeltaT64(uint32_t *cnt_last);
float DWT_GetTimeline_s(void);
float DWT_GetTimeline_ms(void);
uint64_t DWT_GetTimeline_us(void);
void DWT_Delay(float Delay);
void DWT_SysTimeUpdate(void);

extern DWT_Time_t SysTime;

#endif /* BSP_DWT_H_ */
