#include "arm_gravity_compensation.h"
#include "math.h"
#include "stddef.h"

#define PI 3.14159265358979323846

void Arm_Gravity_Compensation(const Arm_Gravity_Param_t *param,
                          float p1_pos, float p2_pos, float p3_pos,
                          Arm_Gravity_Torque_t *torque)
{
    // 传入的p1_pos，p2_pos和p3_pos都应向上转为正
    if (param == NULL || torque == NULL)
    {
        return;
    }

    float G1 = param->link[0].loading * GRAVITY_ACC;
    float G2 = param->link[1].loading * GRAVITY_ACC;
    float G3 = param->link[2].loading * GRAVITY_ACC;

    float p1_angle = p1_pos + param->link[0].init_angle;
    float p2_angle = p2_pos + param->link[1].init_angle - p1_angle;
    float p3_angle = p3_pos + PI - param->link[2].init_angle + p2_angle;

    float c1 = cosf(p1_angle);
    float c2 = cosf(p2_angle);
    float c3 = cosf(p3_angle);

    torque->Pitch3 = G3 * param->link[2].cm_distance * c3;

    torque->Pitch2 = G2 * param->link[1].cm_distance * c2
                   + G3 * (param->link[1].link_len * c2
                         + param->link[2].cm_distance * c3);

    torque->Pitch1 = G1 * param->link[0].cm_distance * c1
                   + G2 * (param->link[0].link_len * c1
                         - param->link[1].cm_distance * c2)
                   + G3 * (param->link[0].link_len * c1
                         - param->link[1].link_len * c2
                         - param->link[2].cm_distance * c3);
}
