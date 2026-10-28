#ifndef  __ARM_GRAVITY_COMPENSATION_H
#define  __ARM_GRAVITY_COMPENSATION_H

#include "stdint.h"

#define GRAVITY_ACC  9.8f

/* 单根连杆参数 */
typedef struct
{
    float loading;        /* 本连杆负载质量(不含本关节电机)，kg            */
    float link_len;       /* 本关节轴心到下一关节轴心的连线长度，m；末端填 0 */
    float cm_distance;    /* 本关节轴心到本连杆负载质心的距离，m           */
    float init_angle;     /* 自然放置时Pitch1和Pitch2轴心连线与水平面的夹角或2和3轴连线与1和2轴连线的夹角，rad */
    float cm_deflection;  /* 质心和轴心连线与轴心和轴心连线的偏移角，rad  */
} Arm_Gravity_Link_t;

/* 三关节机械臂重力补偿参数 */
typedef struct
{
    Arm_Gravity_Link_t link[3];
} Arm_Gravity_Param_t;

/* 重力矩补偿输出 */
typedef struct
{
    float Pitch1;
    float Pitch2;
    float Pitch3;
} Arm_Gravity_Torque_t;

/* 重力矩前馈补偿
 * 输入: param  机械臂参数
 *       p1_pos, p2_pos, p3_pos  三个关节位置(向上为正)
 * 输出: torque 三个关节的重力补偿力矩
 */
void Arm_Gravity_Compensation(const Arm_Gravity_Param_t *param,
                          float p1_pos, float p2_pos, float p3_pos,
                          Arm_Gravity_Torque_t *torque);

#endif
