/**
 ******************************************************************************
 * @file    test_bus.c
 * @brief   RM_Bus_Send() 的主机侧实现：录帧 + 可控返回值
 ******************************************************************************
 */
#include <string.h>

#include "test_bus.h"

static test_bus_frame_t g_frames[TEST_BUS_CAPACITY];
static unsigned         g_count;
static unsigned         g_dropped;
static int              g_result;

void test_bus_reset(void)
{
    memset(g_frames, 0, sizeof(g_frames));
    g_count   = 0U;
    g_dropped = 0U;
    g_result  = 0;
}

unsigned test_bus_count(void)
{
    return g_count;
}

const test_bus_frame_t *test_bus_at(unsigned index)
{
    if (index >= g_count) {
        return 0;
    }
    return &g_frames[index];
}

const test_bus_frame_t *test_bus_last(void)
{
    if (g_count == 0U) {
        return 0;
    }
    return &g_frames[g_count - 1U];
}

void test_bus_set_result(int rc)
{
    g_result = rc;
}

unsigned test_bus_dropped(void)
{
    return g_dropped;
}

/* 被测代码调用的就是这一个函数（interface/Inc/can_port.h） -----------------*/
int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
    if (g_count < TEST_BUS_CAPACITY) {
        g_frames[g_count].handle = handle;
        g_frames[g_count].id     = std_id;
        memcpy(g_frames[g_count].data, data, 8U);
        g_count++;
    } else {
        g_dropped++;
    }

    return g_result;
}
