/**
 ******************************************************************************
 * @file    test_bus.h
 * @brief   SIL 用的假 CAN 总线：把 RM_Bus_Send() 发出的帧原样录下来
 ******************************************************************************
 * @note    protocol/ 下的电机驱动只通过 interface/Inc/can_port.h 里的
 *         RM_Bus_Send() 跟外界说话，这就是唯一的硬件接口。
 *         在主机上把它实现成"录一帧到数组里"，电机驱动的全部逻辑
 *         （限幅、字节序、位打包、槽位顺序）就都能被完整验证，不需要真板子。
 *
 *         被测代码看到的只是一个返回 0 的正常总线；测试代码则能检查
 *         发了几帧、每帧 ID 是多少、8 字节内容是什么。
 ******************************************************************************
 */
#ifndef RM_TEST_BUS_H
#define RM_TEST_BUS_H

#include <stdint.h>

/** @brief 录下来的一帧标准 CAN 数据帧 */
typedef struct
{
    void     *handle;      /**< 调用方传进来的 CAN 句柄，用来验证"是否传错总线" */
    uint16_t  id;          /**< 标准帧 ID */
    uint8_t   data[8];     /**< 数据段 */
} test_bus_frame_t;

/** @brief 一帧都不许丢：超过这个数量说明被测函数在死循环里发帧 */
#define TEST_BUS_CAPACITY 64U

/** @brief 清空录音 + 把返回值恢复成 0（成功） */
void test_bus_reset(void);

/** @brief 已录到的帧数 */
unsigned test_bus_count(void);

/** @brief 取第 index 帧（越界返回 NULL） */
const test_bus_frame_t *test_bus_at(unsigned index);

/** @brief 取最后一帧（一帧都没发时返回 NULL） */
const test_bus_frame_t *test_bus_last(void);

/**
 * @brief  设定 RM_Bus_Send() 之后的返回值，用来模拟发送失败
 * @param  rc 0 成功；非 0 失败（驱动应把它原样返回给调用方）
 */
void test_bus_set_result(int rc);

/** @brief 因超出容量而丢掉的帧数，用例里应断言为 0 */
unsigned test_bus_dropped(void);

#endif /* RM_TEST_BUS_H */
