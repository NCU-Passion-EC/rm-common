/**
 ******************************************************************************
 * @file    arm_gravity_test.c
 * @brief   三关节机械臂重力补偿（arm_gravity_compensation）在环测试
 ******************************************************************************
 * @note    重力补偿是"参数一错，机械臂就自己往下掉或者自己往上窜"的东西，
 *          而且它没有反馈闭环兜底——力矩算错多少，机械臂就错多少。
 *
 *          测试分两类：
 *            1) 手算值：水平/竖直/两连杆/三连杆四个姿态的解析解，
 *               数字是算出来的，不是从代码里抄的。
 *            2) 性质测试：这些性质与实现无关，只要物理模型对就必须成立——
 *                 · 负载加倍 -> 力矩加倍（对质量线性）
 *                 · 两组负载叠加 -> 力矩相加（线性系统）
 *                 · 倒挂竖直姿态 -> 重力力臂为零，力矩必须为 0
 *                 · 单连杆转过 180° -> 力矩反号
 *                 · init_angle 与编码器零点的一致性
 *          再加上一片姿态/参数的随机网格与参考模型对拍，把代数错误逼出来。
 ******************************************************************************
 */
#include <math.h>
#include <string.h>

#include "arm_gravity_compensation.h"
#include "test.h"

#define PI_F 3.14159265358979f
#define PI_D 3.14159265358979323846

/*==============================================================================
 * 参考模型（按连杆几何独立推导，用 double 计算，避免与被测代码共享误差）
 *   t1 = p1 + init1
 *   t2 = p2 + init2 - t1
 *   t3 = p3 + PI - init3 + t2
 *   Pitch3 = m3 g d3 cos(t3 + def3)
 *   Pitch2 = m2 g d2 cos(t2 + def2) + m3 g (l2 cos t2 + d3 cos(t3 + def3))
 *   Pitch1 = m1 g d1 cos(t1 + def1) + m2 g (l1 cos t1 - d2 cos(t2 + def2))
 *          + m3 g (l1 cos t1 - l2 cos t2 - d3 cos(t3 + def3))
 *============================================================================*/
static void ref_torque(const Arm_Gravity_Param_t *prm,
                       double p1, double p2, double p3,
                       double *tau1, double *tau2, double *tau3)
{
    const Arm_Gravity_Link_t *L = prm->link;
    double g = (double)GRAVITY_ACC;

    double t1 = p1 + L[0].init_angle;
    double t2 = p2 + L[1].init_angle - t1;
    double t3 = p3 + PI_D - L[2].init_angle + t2;

    double m1 = L[0].loading, m2 = L[1].loading, m3 = L[2].loading;
    double d1 = L[0].cm_distance, d2 = L[1].cm_distance, d3 = L[2].cm_distance;
    double l1 = L[0].link_len, l2 = L[1].link_len;
    double f1 = L[0].cm_deflection, f2 = L[1].cm_deflection, f3 = L[2].cm_deflection;

    *tau3 = g * m3 * d3 * cos(t3 + f3);
    *tau2 = g * (m2 * d2 * cos(t2 + f2) + m3 * (l2 * cos(t2) + d3 * cos(t3 + f3)));
    *tau1 = g * (m1 * d1 * cos(t1 + f1)
               + m2 * (l1 * cos(t1) - d2 * cos(t2 + f2))
               + m3 * (l1 * cos(t1) - l2 * cos(t2) - d3 * cos(t3 + f3)));
}

/** @brief 只给第 index 根连杆加载荷，其余清零 */
static void param_single(Arm_Gravity_Param_t *p, unsigned index, float m,
                         float link_len, float cm, float init_angle, float deflect)
{
    memset(p, 0, sizeof(*p));
    p->link[index].loading       = m;
    p->link[index].link_len      = link_len;
    p->link[index].cm_distance   = cm;
    p->link[index].init_angle    = init_angle;
    p->link[index].cm_deflection = deflect;
}

/*==============================================================================
 * 一、手算值
 *============================================================================*/

static void case_hand_computed(void)
{
    Arm_Gravity_Param_t prm;
    Arm_Gravity_Torque_t out;

    /* 1) 单连杆水平：力臂 = 质心距离，tau = m g d = 1*9.8*0.1 = 0.98 */
    param_single(&prm, 0U, 1.0f, 0.2f, 0.1f, 0.0f, 0.0f);
    memset(&out, 0, sizeof(out));
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.0f, &out);
    CHECK_NEAR(out.Pitch1, 0.98, 1e-5);
    CHECK_NEAR(out.Pitch2, 0.0, 1e-6);
    CHECK_NEAR(out.Pitch3, 0.0, 1e-6);

    /* 2) 单连杆竖直：力臂为 0 */
    Arm_Gravity_Compensation(&prm, PI_F / 2.0f, PI_F / 2.0f, PI_F / 2.0f, &out);
    CHECK_NEAR(out.Pitch1, 0.0, 1e-5);
    CHECK_NEAR(out.Pitch2, 0.0, 1e-6);
    CHECK_NEAR(out.Pitch3, 0.0, 1e-6);

    /* 3) 两连杆水平：
     *      Pitch2 = m2 g d2            = 0.5*9.8*0.1 = 0.49
     *      Pitch1 = m1 g d1 + m2 g (l1 - d2) = 0.98 + 0.5*9.8*0.1 = 1.47 */
    memset(&prm, 0, sizeof(prm));
    prm.link[0].loading = 1.0f; prm.link[0].link_len = 0.2f; prm.link[0].cm_distance = 0.1f;
    prm.link[1].loading = 0.5f; prm.link[1].link_len = 0.0f; prm.link[1].cm_distance = 0.1f;
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.0f, &out);
    CHECK_NEAR(out.Pitch1, 1.47, 1e-5);
    CHECK_NEAR(out.Pitch2, 0.49, 1e-5);
    CHECK_NEAR(out.Pitch3, 0.0, 1e-6);

    /* 4) 三连杆，编码器全 0：
     *   按本模块的角度定义有 t1 = 0, t2 = 0-0 = 0, t3 = 0 + PI + 0 = PI，
     *   也就是前两根连杆水平、第三根转到反方向（cos(PI) = -1）。手算：
     *      Pitch3 = m3 g d3 cos(PI)                        = -0.294
     *      Pitch2 = m2 g d2 + m3 g (l2 + d3 cos(PI))       = 0.49 + 0.3*9.8*0.05 = 0.637
     *      Pitch1 = m1 g d1 + m2 g (l1 - d2)
     *             + m3 g (l1 - l2 - d3 cos(PI))           = 0.98+0.49+0.3*9.8*0.15 = 1.911
     *   注意 l2 = link[1].link_len = 0.15，d2 = link[1].cm_distance = 0.1。 */
    memset(&prm, 0, sizeof(prm));
    prm.link[0].loading = 1.0f; prm.link[0].link_len = 0.2f;  prm.link[0].cm_distance = 0.1f;
    prm.link[1].loading = 0.5f; prm.link[1].link_len = 0.15f; prm.link[1].cm_distance = 0.1f;
    prm.link[2].loading = 0.3f; prm.link[2].link_len = 0.0f;  prm.link[2].cm_distance = 0.1f;
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.0f, &out);
    CHECK_NEAR(out.Pitch1, 1.911, 1e-4);
    CHECK_NEAR(out.Pitch2, 0.637, 1e-4);
    CHECK_NEAR(out.Pitch3, -0.294, 1e-4);

    /* 5) 质心偏角 90°：力臂由 d 变成 0（cos90=0），水平姿态下该关节不再受重力矩 */
    param_single(&prm, 0U, 1.0f, 0.2f, 0.1f, 0.0f, (float)(PI_D / 2.0));
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.0f, &out);
    CHECK_NEAR(out.Pitch1, 0.0, 1e-5);
}

/*==============================================================================
 * 二、与参考模型对拍（姿态/参数网格）
 *============================================================================*/

static void case_reference_grid(void)
{
    unsigned round;

    test_rand_reset(0xA6A6A6U);

    for (round = 0U; round < 200U; round++) {
        Arm_Gravity_Param_t prm;
        Arm_Gravity_Torque_t out;
        double tau1, tau2, tau3;
        float  p1, p2, p3;

        for (unsigned i = 0U; i < 3U; i++) {
            prm.link[i].loading       = (float)test_rand_range(0U, 300U) / 100.0f;
            prm.link[i].link_len      = (float)test_rand_range(0U, 40U) / 100.0f;
            prm.link[i].cm_distance   = (float)test_rand_range(0U, 25U) / 100.0f;
            prm.link[i].init_angle    = (float)test_rand_range(0U, 628U) / 100.0f - PI_F;
            prm.link[i].cm_deflection = (float)test_rand_range(0U, 314U) / 100.0f - PI_F / 2.0f;
        }

        p1 = (float)test_rand_range(0U, 628U) / 100.0f - PI_F;
        p2 = (float)test_rand_range(0U, 628U) / 100.0f - PI_F;
        p3 = (float)test_rand_range(0U, 628U) / 100.0f - PI_F;

        Arm_Gravity_Compensation(&prm, p1, p2, p3, &out);
        ref_torque(&prm, p1, p2, p3, &tau1, &tau2, &tau3);

        CHECK_NEAR(out.Pitch1, tau1, 2e-4);
        CHECK_NEAR(out.Pitch2, tau2, 2e-4);
        CHECK_NEAR(out.Pitch3, tau3, 2e-4);
    }
}

/*==============================================================================
 * 三、与实现无关的物理性质
 *============================================================================*/

static void case_linear_in_loading(void)
{
    Arm_Gravity_Param_t one;
    Arm_Gravity_Param_t two;
    Arm_Gravity_Torque_t out_one;
    Arm_Gravity_Torque_t out_two;

    memset(&one, 0, sizeof(one));
    one.link[0].loading = 1.0f; one.link[0].link_len = 0.3f; one.link[0].cm_distance = 0.12f;
    one.link[1].loading = 0.7f; one.link[1].link_len = 0.2f; one.link[1].cm_distance = 0.09f;
    one.link[2].loading = 0.4f; one.link[2].link_len = 0.0f; one.link[2].cm_distance = 0.06f;
    memcpy(&two, &one, sizeof(two));

    Arm_Gravity_Compensation(&one, 0.3f, -0.4f, 0.5f, &out_one);

    /* 负载整体加倍：三个关节的补偿力矩必须精确加倍 */
    for (unsigned i = 0U; i < 3U; i++) {
        two.link[i].loading *= 2.0f;
    }
    Arm_Gravity_Compensation(&two, 0.3f, -0.4f, 0.5f, &out_two);

    CHECK_NEAR(out_two.Pitch1, 2.0 * out_one.Pitch1, 1e-4);
    CHECK_NEAR(out_two.Pitch2, 2.0 * out_one.Pitch2, 1e-4);
    CHECK_NEAR(out_two.Pitch3, 2.0 * out_one.Pitch3, 1e-4);

    /* 只加第 2 根连杆：Pitch3 只该涨第 2 根那部分，而 Pitch1/Pitch2 的变化量
       等于"单独加载第 2 根连杆"的结果（线性叠加） */
    {
        Arm_Gravity_Param_t only2;
        Arm_Gravity_Torque_t out_only2;

        memcpy(&two, &one, sizeof(two));
        two.link[1].loading += 0.9f;
        Arm_Gravity_Compensation(&two, 0.3f, -0.4f, 0.5f, &out_two);

        /* 几何必须与 one 完全一致，只把负载挪到第 2 根上：
           第 2 根连杆对 Pitch1 的贡献还乘着第 1 根的长度，几何不同就不成立 */
        memcpy(&only2, &one, sizeof(only2));
        only2.link[0].loading = 0.0f;
        only2.link[1].loading = 0.9f;
        only2.link[2].loading = 0.0f;
        Arm_Gravity_Compensation(&only2, 0.3f, -0.4f, 0.5f, &out_only2);

        CHECK_NEAR(out_two.Pitch1 - out_one.Pitch1, out_only2.Pitch1, 1e-4);
        CHECK_NEAR(out_two.Pitch2 - out_one.Pitch2, out_only2.Pitch2, 1e-4);
        CHECK_NEAR(out_two.Pitch3 - out_one.Pitch3, out_only2.Pitch3, 1e-4);
    }
}

static void case_zero_at_vertical(void)
{
    Arm_Gravity_Param_t prm;
    Arm_Gravity_Torque_t out;

    /* "三根连杆全部竖直"对应的编码器输入不是 (π/2,π/2,π/2)，而是 (π/2, π, -π)：
     *   t1 = p1                = π/2
     *   t2 = p2 - t1           = π - π/2   = π/2
     *   t3 = p3 + π + t2       = -π + π + π/2 = π/2
     * 三者绝对角都是 π/2（竖直），cos 全为 0，重力力臂为零，补偿力矩必须全部为 0。 */
    memset(&prm, 0, sizeof(prm));
    for (unsigned i = 0U; i < 3U; i++) {
        prm.link[i].loading     = 1.0f + (float)i;
        prm.link[i].cm_distance = 0.1f;
        prm.link[i].link_len    = (i < 2U) ? 0.2f : 0.0f;
    }

    Arm_Gravity_Compensation(&prm, PI_F / 2.0f, PI_F, -PI_F, &out);
    CHECK_NEAR(out.Pitch1, 0.0, 1e-5);
    CHECK_NEAR(out.Pitch2, 0.0, 1e-5);
    CHECK_NEAR(out.Pitch3, 0.0, 1e-5);
}

static void case_symmetry(void)
{
    Arm_Gravity_Param_t prm;
    Arm_Gravity_Torque_t a;
    Arm_Gravity_Torque_t b;

    /* 单连杆绕轴转 180°：力臂反向，力矩反号 */
    param_single(&prm, 0U, 2.0f, 0.0f, 0.15f, 0.0f, 0.0f);
    Arm_Gravity_Compensation(&prm, 0.2f, 0.0f, 0.0f, &a);
    Arm_Gravity_Compensation(&prm, 0.2f + PI_F, 0.0f, 0.0f, &b);
    CHECK_NEAR(a.Pitch1 + b.Pitch1, 0.0, 1e-4);
    CHECK(fabsf(a.Pitch1) > 1.0f);       /* 确认这个姿态确实有力矩，别测了个 0 对 0 */

    /* 第三关节同理（它的力矩只由自身连杆决定） */
    param_single(&prm, 2U, 0.8f, 0.0f, 0.15f, 0.0f, 0.0f);
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.1f, &a);
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.1f + PI_F, &b);
    CHECK_NEAR(a.Pitch3 + b.Pitch3, 0.0, 1e-4);
    CHECK(fabsf(a.Pitch3) > 1.0f);
}

static void case_init_angle_equivalence(void)
{
    Arm_Gravity_Param_t a;
    Arm_Gravity_Param_t b;
    Arm_Gravity_Torque_t out_a;
    Arm_Gravity_Torque_t out_b;
    const float delta = 0.37f;

    /* init_angle 的语义是"自然放置时轴心连线与水平面的夹角"，
       所以 (init += delta, p 不变) 必须与 (p += delta, init 不变) 完全等价。
       这条能抓住"init 参与了计算但符号/位置写错"的问题。 */
    memset(&a, 0, sizeof(a));
    a.link[0].loading = 1.0f; a.link[0].link_len = 0.2f; a.link[0].cm_distance = 0.1f;
    a.link[1].loading = 0.6f; a.link[1].link_len = 0.15f; a.link[1].cm_distance = 0.08f;
    memcpy(&b, &a, sizeof(b));

    a.link[0].init_angle = delta;
    b.link[0].init_angle = 0.0f;

    Arm_Gravity_Compensation(&a, 0.1f, 0.2f, 0.3f, &out_a);
    Arm_Gravity_Compensation(&b, 0.1f + delta, 0.2f, 0.3f, &out_b);

    CHECK_NEAR(out_a.Pitch1, out_b.Pitch1, 1e-4);
    CHECK_NEAR(out_a.Pitch2, out_b.Pitch2, 1e-4);
    CHECK_NEAR(out_a.Pitch3, out_b.Pitch3, 1e-4);

    /* 第二根连杆的 init_angle 同理 */
    memset(&a, 0, sizeof(a));
    a.link[0].loading = 1.0f; a.link[0].link_len = 0.2f; a.link[0].cm_distance = 0.1f;
    a.link[1].loading = 0.6f; a.link[1].link_len = 0.15f; a.link[1].cm_distance = 0.08f;
    memcpy(&b, &a, sizeof(b));
    a.link[1].init_angle = delta;
    b.link[1].init_angle = 0.0f;
    Arm_Gravity_Compensation(&a, 0.1f, 0.2f, 0.3f, &out_a);
    Arm_Gravity_Compensation(&b, 0.1f, 0.2f + delta, 0.3f, &out_b);
    CHECK_NEAR(out_a.Pitch2, out_b.Pitch2, 1e-4);
}

static void case_no_load_and_null(void)
{
    Arm_Gravity_Param_t prm;
    Arm_Gravity_Torque_t out;

    /* 空负载：输出必须干净地全 0 */
    memset(&prm, 0, sizeof(prm));
    out.Pitch1 = out.Pitch2 = out.Pitch3 = 123.0f;
    Arm_Gravity_Compensation(&prm, 0.4f, -0.2f, 0.9f, &out);
    CHECK_NEAR(out.Pitch1, 0.0, 1e-9);
    CHECK_NEAR(out.Pitch2, 0.0, 1e-9);
    CHECK_NEAR(out.Pitch3, 0.0, 1e-9);

    /* 空指针：不崩、不乱写 */
    out.Pitch1 = 7.0f;
    Arm_Gravity_Compensation(NULL, 0.0f, 0.0f, 0.0f, &out);
    CHECK_NEAR(out.Pitch1, 7.0, 1e-9);
    Arm_Gravity_Compensation(&prm, 0.0f, 0.0f, 0.0f, NULL);
    CHECK(1);
}

int main(void)
{
    TEST_SUITE("arm gravity compensation");

    TEST_CASE("手算姿态值")               { case_hand_computed(); }
    TEST_CASE("随机网格与参考模型对拍")   { case_reference_grid(); }
    TEST_CASE("对负载线性/可叠加")        { case_linear_in_loading(); }
    TEST_CASE("三连杆全竖直时力矩为零")   { case_zero_at_vertical(); }
    TEST_CASE("翻转 180° 力矩反号")       { case_symmetry(); }
    TEST_CASE("init_angle 与零点一致")    { case_init_angle_equivalence(); }
    TEST_CASE("零负载与空指针")           { case_no_load_and_null(); }

    return TEST_DONE();
}
