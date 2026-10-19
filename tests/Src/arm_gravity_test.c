#include <stdio.h>
#include <string.h>
#include <math.h>

#include "arm_gravity_compensation.h"

/* 重力补偿算法在环测试
 * 各用例把各连杆 init_angle 设为 0, 再由目标绝对角反推编码器位置输入:
 *   p1 = t1
 *   p2 = t2 + t1
 *   p3 = t3 - PI - t2
 * 水平姿态对应目标角 (0, 0, 0), 竖直姿态对应 (pi/2, pi/2, pi/2)。
 */

#define PI_F        3.14159265358979f
#define TOL         1e-4f       /* 浮点比较的绝对容差 */

static int fail_count = 0;

/* 比较单个数值, 超出容差时计数并打印差异 */
static void check_near(const char *label, float got, float expect)
{
    if (fabsf(got - expect) > TOL)
    {
        printf("FAIL: %-22s got %.6f expect %.6f\n", label, got, expect);
        fail_count++;
    }
    else
    {
        printf("ok  : %-22s %.6f\n", label, got);
    }
}

/* 由目标绝对角反推三个关节位置输入(init_angle 均为 0) */
static void pose_input(float t1, float t2, float t3, float p[3])
{
    p[0] = t1;
    p[1] = t2 + t1;
    p[2] = t3 - PI_F - t2;
}

int main(void)
{
    Arm_Gravity_Param_t param;
    Arm_Gravity_Torque_t out;
    float p[3];

    printf("=== Arm Gravity Compensation SIL ===\n");

    /* 用例 1: 仅连杆 1 有负载, 水平姿态
     *   Pitch1 = m1*g*z1
     */
    {
        memset(&param, 0, sizeof(param));
        param.link[0].loading = 1.0f;
        param.link[0].link_len = 0.2f;
        param.link[0].cm_distance = 0.1f;
        pose_input(0.0f, 0.0f, 0.0f, p);
        Arm_Gravity_Compensation(&param, p[0], p[1], p[2], &out);
        check_near("1 single horizontal P1", out.Pitch1, 0.98f);
        check_near("1 single horizontal P2", out.Pitch2, 0.0f);
        check_near("1 single horizontal P3", out.Pitch3, 0.0f);
    }

    /* 用例 2: 同用例 1 参数, 竖直姿态, 各关节重力矩均为零 */
    {
        memset(&param, 0, sizeof(param));
        param.link[0].loading = 1.0f;
        param.link[0].link_len = 0.2f;
        param.link[0].cm_distance = 0.1f;
        pose_input(PI_F / 2.0f, PI_F / 2.0f, PI_F / 2.0f, p);
        Arm_Gravity_Compensation(&param, p[0], p[1], p[2], &out);
        check_near("2 single vertical P1", out.Pitch1, 0.0f);
        check_near("2 single vertical P2", out.Pitch2, 0.0f);
        check_near("2 single vertical P3", out.Pitch3, 0.0f);
    }

    /* 用例 3: 连杆 1、2 有负载, 水平姿态
     *   Pitch2 = m2*g*z2
     *   Pitch1 = m1*g*z1 + m2*g*(l1 - z2)
     */
    {
        memset(&param, 0, sizeof(param));
        param.link[0].loading = 1.0f;
        param.link[0].link_len = 0.2f;
        param.link[0].cm_distance = 0.1f;
        param.link[1].loading = 0.5f;
        param.link[1].link_len = 0.0f;
        param.link[1].cm_distance = 0.1f;
        pose_input(0.0f, 0.0f, 0.0f, p);
        Arm_Gravity_Compensation(&param, p[0], p[1], p[2], &out);
        check_near("3 two-link horizontal P1", out.Pitch1, 1.47f);
        check_near("3 two-link horizontal P2", out.Pitch2, 0.49f);
        check_near("3 two-link horizontal P3", out.Pitch3, 0.0f);
    }

    /* 用例 4: 三连杆均有负载, 水平姿态
     *   Pitch3 = m3*g*z3
     *   Pitch2 = m2*g*z2 + m3*g*(l2 + z3)
     *   Pitch1 = m1*g*z1 + m2*g*(l1 - z2) + m3*g*(l1 - l2 - z3)
     */
    {
        memset(&param, 0, sizeof(param));
        param.link[0].loading = 1.0f;
        param.link[0].link_len = 0.2f;
        param.link[0].cm_distance = 0.1f;
        param.link[1].loading = 0.5f;
        param.link[1].link_len = 0.15f;
        param.link[1].cm_distance = 0.1f;
        param.link[2].loading = 0.3f;
        param.link[2].link_len = 0.0f;
        param.link[2].cm_distance = 0.1f;
        pose_input(0.0f, 0.0f, 0.0f, p);
        Arm_Gravity_Compensation(&param, p[0], p[1], p[2], &out);
        check_near("4 three-link horizontal P1", out.Pitch1, 1.323f);
        check_near("4 three-link horizontal P2", out.Pitch2, 1.225f);
        check_near("4 three-link horizontal P3", out.Pitch3, 0.294f);
    }

    /* 用例 5: 同用例 4 参数, 竖直姿态, 各关节重力矩均为零 */
    {
        memset(&param, 0, sizeof(param));
        param.link[0].loading = 1.0f;
        param.link[0].link_len = 0.2f;
        param.link[0].cm_distance = 0.1f;
        param.link[1].loading = 0.5f;
        param.link[1].link_len = 0.15f;
        param.link[1].cm_distance = 0.1f;
        param.link[2].loading = 0.3f;
        param.link[2].link_len = 0.0f;
        param.link[2].cm_distance = 0.1f;
        pose_input(PI_F / 2.0f, PI_F / 2.0f, PI_F / 2.0f, p);
        Arm_Gravity_Compensation(&param, p[0], p[1], p[2], &out);
        check_near("5 three-link vertical P1", out.Pitch1, 0.0f);
        check_near("5 three-link vertical P2", out.Pitch2, 0.0f);
        check_near("5 three-link vertical P3", out.Pitch3, 0.0f);
    }

    if (fail_count > 0)
    {
        printf("ARM GRAVITY SIL FAILED (%d)\n", fail_count);
        return 1;
    }
    printf("ARM GRAVITY SIL PASSED\n");
    return 0;
}
