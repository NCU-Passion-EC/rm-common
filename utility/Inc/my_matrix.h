#ifndef __MY_MATRIX_H
#define __MY_MATRIX_H

#include <stdint.h>
#include <math.h>

// 定义状态码
#define ARM_MATH_SUCCESS       0
#define ARM_MATH_SIZE_MISMATCH 1
#define ARM_MATH_SINGULAR      2   // 矩阵奇异（不可逆），区别于"尺寸不匹配"

// 模拟 ARM DSP 的矩阵结构体
typedef struct {
    uint16_t numRows;
    uint16_t numCols;
    float *pData;
} arm_matrix_instance_f32;

// 初始化矩阵
void arm_mat_init_f32(arm_matrix_instance_f32 *S, uint16_t nRows, uint16_t nCols, float *pData);
// 矩阵加法/减法/乘法
int arm_mat_add_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst);
int arm_mat_sub_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst);
int arm_mat_mult_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst);
// 矩阵转置/求逆
int arm_mat_trans_f32(const arm_matrix_instance_f32 *pSrc, arm_matrix_instance_f32 *pDst);
int arm_mat_inverse_f32(const arm_matrix_instance_f32 *pSrc, arm_matrix_instance_f32 *pDst);

#endif
