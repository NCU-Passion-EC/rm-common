#include "my_matrix.h"
#include <string.h>

void arm_mat_init_f32(arm_matrix_instance_f32 *S, uint16_t nRows, uint16_t nCols, float *pData) {
    S->numRows = nRows;
    S->numCols = nCols;
    S->pData = pData;
}

int arm_mat_add_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst) {
    if (pSrcA->numRows != pSrcB->numRows || pSrcA->numCols != pSrcB->numCols) return ARM_MATH_SIZE_MISMATCH;
    uint32_t total = pSrcA->numRows * pSrcA->numCols;
    for (uint32_t i = 0; i < total; i++) {
        pDst->pData[i] = pSrcA->pData[i] + pSrcB->pData[i];
    }
    return ARM_MATH_SUCCESS;
}

int arm_mat_sub_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst) {
    if (pSrcA->numRows != pSrcB->numRows || pSrcA->numCols != pSrcB->numCols) return ARM_MATH_SIZE_MISMATCH;
    uint32_t total = pSrcA->numRows * pSrcA->numCols;
    for (uint32_t i = 0; i < total; i++) {
        pDst->pData[i] = pSrcA->pData[i] - pSrcB->pData[i];
    }
    return ARM_MATH_SUCCESS;
}

int arm_mat_mult_f32(const arm_matrix_instance_f32 *pSrcA, const arm_matrix_instance_f32 *pSrcB, arm_matrix_instance_f32 *pDst) {
    if (pSrcA->numCols != pSrcB->numRows) return ARM_MATH_SIZE_MISMATCH;
    for (uint16_t i = 0; i < pSrcA->numRows; i++) {
        for (uint16_t j = 0; j < pSrcB->numCols; j++) {
            float sum = 0.0f;
            for (uint16_t k = 0; k < pSrcA->numCols; k++) {
                sum += pSrcA->pData[i * pSrcA->numCols + k] * pSrcB->pData[k * pSrcB->numCols + j];
            }
            pDst->pData[i * pDst->numCols + j] = sum;
        }
    }
    return ARM_MATH_SUCCESS;
}

int arm_mat_trans_f32(const arm_matrix_instance_f32 *pSrc, arm_matrix_instance_f32 *pDst) {
    for (uint16_t i = 0; i < pSrc->numRows; i++) {
        for (uint16_t j = 0; j < pSrc->numCols; j++) {
            pDst->pData[j * pDst->numCols + i] = pSrc->pData[i * pSrc->numCols + j];
        }
    }
    return ARM_MATH_SUCCESS;
}

// 由于卡尔曼滤波里的矩阵很小(通常最大也就4x4)，直接用高斯-约当消元法求逆即可
int arm_mat_inverse_f32(const arm_matrix_instance_f32 *pSrc, arm_matrix_instance_f32 *pDst) {
    if (pSrc->numRows != pSrc->numCols) return ARM_MATH_SIZE_MISMATCH;
    uint16_t n = pSrc->numRows;
    
    // 先把源数据拷贝到目标矩阵
    memcpy(pDst->pData, pSrc->pData, n * n * sizeof(float));
    
    // 创建一个单位矩阵
    float temp[16]; // 假设最大4x4，如果更大请改大这个数字
    for (uint16_t i = 0; i < n; i++) {
        for (uint16_t j = 0; j < n; j++) {
            temp[i * n + j] = (i == j) ? 1.0f : 0.0f;
        }
    }
    
    // 高斯-约当消元
    for (uint16_t i = 0; i < n; i++) {
        float pivot = pDst->pData[i * n + i];
        if (fabsf(pivot) < 1e-6f) return ARM_MATH_SIZE_MISMATCH; // 奇异矩阵
        
        for (uint16_t j = 0; j < n; j++) {
            pDst->pData[i * n + j] /= pivot;
            temp[i * n + j] /= pivot;
        }
        
        for (uint16_t k = 0; k < n; k++) {
            if (k != i) {
                float factor = pDst->pData[k * n + i];
                for (uint16_t j = 0; j < n; j++) {
                    pDst->pData[k * n + j] -= factor * pDst->pData[i * n + j];
                    temp[k * n + j] -= factor * temp[i * n + j];
                }
            }
        }
    }
    memcpy(pDst->pData, temp, n * n * sizeof(float));
    return ARM_MATH_SUCCESS;
}
