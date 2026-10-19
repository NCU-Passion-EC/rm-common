/* 本文件仅用于个人计算机环境(gcc)下的算法在环测试:
 * 公共仓 arm_gravity_compensation.c 在嵌入式工程中包含 Keil 提供的
 * arm_math.h 并使用 arm_cos_f32; gcc 环境没有 DSP 库,
 * 这里以标准库 cosf 提供等价声明, 并补上工程中由其他头文件给出的 PI 宏。
 * 该文件不参与 Keil 编译(Keil 的 IncludePath 不包含 test 目录)。
 */
#ifndef __ARM_MATH_TEST_STUB_H
#define __ARM_MATH_TEST_STUB_H

#include <math.h>

#ifndef PI
#define PI 3.14159265358979f
#endif

static inline float arm_cos_f32(float x)
{
    return cosf(x);
}

#endif
