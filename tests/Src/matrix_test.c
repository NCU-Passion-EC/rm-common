/**
 ******************************************************************************
 * @file    matrix_test.c
 * @brief   矩阵运算（my_matrix.c）在环测试
 ******************************************************************************
 * @note    这套矩阵是 QuaternionEKF / kalman_filter 的底座。
 *          卡尔曼滤波里唯一的"求逆"就是这里的高斯-约当消元，它一旦算错，
 *          表现是姿态角缓慢发散或者干脆 NaN，而且不会报任何错——所以必须
 *          在主机上直接验 A·A⁻¹ = I，而不是等姿态飘了再回头查。
 *
 *          另外这里刻意把"尺寸不匹配要返回错误码"也当功能测：
 *          ARM_MATH_SIZE_MISMATCH 是调用方唯一的保护手段。
 ******************************************************************************
 */
#include <string.h>

#include "my_matrix.h"
#include "test.h"

#define N_ELEM 16U

/*==============================================================================
 * 工具
 *============================================================================*/

static float g_a[N_ELEM];
static float g_b[N_ELEM];
static float g_c[N_ELEM];

/** @brief 随机可逆矩阵：主对角线加上占优项，保证不奇异 */
static void make_invertible(arm_matrix_instance_f32 *m, float *buf, uint16_t n)
{
    for (uint16_t i = 0U; i < n; i++) {
        for (uint16_t j = 0U; j < n; j++) {
            buf[i * n + j] = ((float)test_rand_range(0U, 200U) - 100.0f) / 100.0f;
            if (i == j) {
                buf[i * n + j] += (float)n;      /* 对角占优 */
            }
        }
    }
    arm_mat_init_f32(m, n, n, buf);
}

/*==============================================================================
 * 用例
 *============================================================================*/

static void case_init_and_add_sub(void)
{
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 b;
    arm_matrix_instance_f32 c;

    arm_mat_init_f32(&a, 2U, 3U, g_a);
    CHECK_INT(a.numRows, 2);
    CHECK_INT(a.numCols, 3);
    CHECK(a.pData == g_a);

    /* 按行优先填充：A = [1 2 3; 4 5 6] */
    for (uint16_t i = 0U; i < 6U; i++) {
        g_a[i] = (float)(i + 1U);
        g_b[i] = (float)(i + 1U) * 10.0f;
    }
    arm_mat_init_f32(&b, 2U, 3U, g_b);
    arm_mat_init_f32(&c, 2U, 3U, g_c);

    CHECK_INT(arm_mat_add_f32(&a, &b, &c), ARM_MATH_SUCCESS);
    CHECK_NEAR(g_c[0], 11.0, 1e-6);
    CHECK_NEAR(g_c[5], 66.0, 1e-6);

    CHECK_INT(arm_mat_sub_f32(&a, &b, &c), ARM_MATH_SUCCESS);
    CHECK_NEAR(g_c[0], -9.0, 1e-6);
    CHECK_NEAR(g_c[3], -36.0, 1e-6);

    /* 尺寸不匹配必须被拒绝，而不是悄悄越界 */
    arm_mat_init_f32(&c, 3U, 2U, g_c);
    CHECK_INT(arm_mat_add_f32(&a, &b, &c), ARM_MATH_SUCCESS);   /* a、b 同尺寸，与 dst 无关 */
    arm_mat_init_f32(&b, 3U, 2U, g_b);
    CHECK_INT(arm_mat_add_f32(&a, &b, &c), ARM_MATH_SIZE_MISMATCH);
    CHECK_INT(arm_mat_sub_f32(&a, &b, &c), ARM_MATH_SIZE_MISMATCH);
}

static void case_multiply(void)
{
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 b;
    arm_matrix_instance_f32 c;

    /* A(2x3) * B(3x2) = C(2x2)，手算：
     *   [1 2 3]   [1 2]      [22 28]
     *   [4 5 6] * [3 4]  =   [49 64]
     *             [5 6]                                */
    {
        float va[6] = { 1, 2, 3, 4, 5, 6 };
        float vb[6] = { 1, 2, 3, 4, 5, 6 };

        arm_mat_init_f32(&a, 2U, 3U, va);
        arm_mat_init_f32(&b, 3U, 2U, vb);
        arm_mat_init_f32(&c, 2U, 2U, g_c);

        CHECK_INT(arm_mat_mult_f32(&a, &b, &c), ARM_MATH_SUCCESS);
        CHECK_NEAR(g_c[0], 22.0, 1e-6);
        CHECK_NEAR(g_c[1], 28.0, 1e-6);
        CHECK_NEAR(g_c[2], 49.0, 1e-6);
        CHECK_NEAR(g_c[3], 64.0, 1e-6);
    }

    /* 维度不匹配：A 的列数必须等于 B 的行数 */
    {
        float va[6] = { 1, 2, 3, 4, 5, 6 };
        float vb[4] = { 1, 2, 3, 4 };

        arm_mat_init_f32(&a, 2U, 3U, va);
        arm_mat_init_f32(&b, 2U, 2U, vb);
        arm_mat_init_f32(&c, 2U, 2U, g_c);
        CHECK_INT(arm_mat_mult_f32(&a, &b, &c), ARM_MATH_SIZE_MISMATCH);
    }

    /* 单位阵不改变任何矩阵 */
    {
        float ident[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
        arm_matrix_instance_f32 m;
        arm_matrix_instance_f32 i3;
        arm_matrix_instance_f32 r;

        for (uint16_t k = 0U; k < 9U; k++) {
            g_a[k] = (float)(k + 1U);
        }
        arm_mat_init_f32(&m, 3U, 3U, g_a);
        arm_mat_init_f32(&i3, 3U, 3U, ident);
        arm_mat_init_f32(&r, 3U, 3U, g_c);

        CHECK_INT(arm_mat_mult_f32(&m, &i3, &r), ARM_MATH_SUCCESS);
        CHECK_MEM(g_c, g_a, 9U * sizeof(float));
    }
}

static void case_transpose(void)
{
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 t;
    arm_matrix_instance_f32 tt;
    float ta[6];
    float tta[6];

    for (uint16_t i = 0U; i < 6U; i++) {
        g_a[i] = (float)(i + 1U);     /* [1 2 3; 4 5 6] */
    }
    arm_mat_init_f32(&a, 2U, 3U, g_a);
    arm_mat_init_f32(&t, 3U, 2U, ta);

    CHECK_INT(arm_mat_trans_f32(&a, &t), ARM_MATH_SUCCESS);
    CHECK_NEAR(ta[0], 1.0, 1e-6);
    CHECK_NEAR(ta[1], 4.0, 1e-6);
    CHECK_NEAR(ta[2], 2.0, 1e-6);
    CHECK_NEAR(ta[5], 6.0, 1e-6);

    /* 转置两次回到原样 */
    arm_mat_init_f32(&tt, 2U, 3U, tta);
    CHECK_INT(arm_mat_trans_f32(&t, &tt), ARM_MATH_SUCCESS);
    CHECK_MEM(tta, g_a, 6U * sizeof(float));
}

static void case_inverse_2x2(void)
{
    float va[4] = { 4.0f, 7.0f, 2.0f, 6.0f };
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 inv;

    /* 行列式 4*6-7*2 = 10，逆 = 1/10 * [6 -7; -2 4] */
    arm_mat_init_f32(&a, 2U, 2U, va);
    arm_mat_init_f32(&inv, 2U, 2U, g_c);

    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SUCCESS);
    CHECK_NEAR(g_c[0], 0.6, 1e-5);
    CHECK_NEAR(g_c[1], -0.7, 1e-5);
    CHECK_NEAR(g_c[2], -0.2, 1e-5);
    CHECK_NEAR(g_c[3], 0.4, 1e-5);
}

static void case_inverse_is_left_inverse(void)
{
    /* 卡尔曼滤波里最大就是 4x4，逐个尺寸验 A·A⁻¹ = I */
    for (uint16_t n = 1U; n <= 4U; n++) {
        arm_matrix_instance_f32 a;
        arm_matrix_instance_f32 inv;
        arm_matrix_instance_f32 prod;
        float eye[16];
        float ibuf[16];

        test_rand_reset(0xA11CEU + n);
        make_invertible(&a, g_a, n);
        arm_mat_init_f32(&inv, n, n, ibuf);
        arm_mat_init_f32(&prod, n, n, g_b);

        CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SUCCESS);

        CHECK_INT(arm_mat_mult_f32(&a, &inv, &prod), ARM_MATH_SUCCESS);

        for (uint16_t i = 0U; i < n * n; i++) {
            eye[i] = ((i / n) == (i % n)) ? 1.0f : 0.0f;
        }
        for (uint16_t i = 0U; i < n * n; i++) {
            CHECK_NEAR(g_b[i], eye[i], 1e-4);
        }
    }
}

static void case_inverse_random_4x4(void)
{
    /* 多来几组，避免"刚好碰上好矩阵"的假通过 */
    for (unsigned round = 0U; round < 32U; round++) {
        arm_matrix_instance_f32 a;
        arm_matrix_instance_f32 inv;
        arm_matrix_instance_f32 prod;
        float ibuf[16];

        test_rand_reset(0x4B4B4BU + round);
        make_invertible(&a, g_a, 4U);
        arm_mat_init_f32(&inv, 4U, 4U, ibuf);
        arm_mat_init_f32(&prod, 4U, 4U, g_b);

        if (arm_mat_inverse_f32(&a, &inv) != ARM_MATH_SUCCESS) {
            CHECK_INT(0, 1);        /* 对角占优矩阵不该被判为奇异 */
            continue;
        }
        CHECK_INT(arm_mat_mult_f32(&a, &inv, &prod), ARM_MATH_SUCCESS);

        for (uint16_t i = 0U; i < 16U; i++) {
            float want = ((i / 4U) == (i % 4U)) ? 1.0f : 0.0f;
            if (fabsf(g_b[i] - want) > 1e-4f) {
                CHECK_NEAR(g_b[i], want, 1e-4);
                break;              /* 一组只报一次，避免刷屏 */
            }
        }
    }
}

static void case_inverse_singular(void)
{
    /* 两行相同 -> 奇异，必须返回"数值求解失败"错误码，
       区别于"尺寸不匹配"（SIZE_MISMATCH），调用方能据此区分两类失败 */
    float va[4] = { 1.0f, 2.0f, 2.0f, 4.0f };
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 inv;

    arm_mat_init_f32(&a, 2U, 2U, va);
    arm_mat_init_f32(&inv, 2U, 2U, g_c);
    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SINGULAR);

    /* 全零矩阵同样是奇异 */
    memset(va, 0, sizeof(va));
    arm_mat_init_f32(&a, 2U, 2U, va);
    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SINGULAR);

    /* 非方阵是尺寸问题，不是奇异 */
    arm_mat_init_f32(&a, 2U, 3U, g_a);
    arm_mat_init_f32(&inv, 3U, 3U, g_c);
    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SIZE_MISMATCH);
}

static void case_inverse_guard_limits(void)
{
    /* 求逆工作区是固定 4x4：阶数超过 4 必须在写入前拒绝，否则越界写坏栈。
       这正是评审点出的"公开接口没有声明支持范围"缺陷。 */
    float big[25];
    arm_matrix_instance_f32 a;
    arm_matrix_instance_f32 inv;

    arm_mat_init_f32(&a, 5U, 5U, big);
    arm_mat_init_f32(&inv, 5U, 5U, g_a);
    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SIZE_MISMATCH);

    /* 空矩阵（0x0）也必须拒绝 */
    arm_mat_init_f32(&a, 0U, 0U, big);
    arm_mat_init_f32(&inv, 0U, 0U, g_a);
    CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SIZE_MISMATCH);

    /* 目标矩阵尺寸与源不一致：拒绝，避免 memcpy 越界 */
    {
        float va[4] = { 4.0f, 7.0f, 2.0f, 6.0f };
        arm_mat_init_f32(&a, 2U, 2U, va);
        arm_mat_init_f32(&inv, 3U, 3U, g_c);
        CHECK_INT(arm_mat_inverse_f32(&a, &inv), ARM_MATH_SIZE_MISMATCH);
    }

    /* 未初始化 / 空指针：拒绝而非崩溃 */
    {
        arm_matrix_instance_f32 empty;
        memset(&empty, 0, sizeof(empty));
        arm_mat_init_f32(&a, 2U, 2U, g_a);
        CHECK_INT(arm_mat_inverse_f32(&a, &empty), ARM_MATH_SIZE_MISMATCH);
        CHECK_INT(arm_mat_inverse_f32(&empty, &a), ARM_MATH_SIZE_MISMATCH);
    }
}

int main(void)
{
    TEST_SUITE("my_matrix (加法/乘法/转置/求逆)");

    TEST_CASE("初始化与加减、尺寸检查")   { case_init_and_add_sub(); }
    TEST_CASE("矩阵乘法与手算值")         { case_multiply(); }
    TEST_CASE("转置与转置两次还原")       { case_transpose(); }
    TEST_CASE("2x2 求逆手算值")           { case_inverse_2x2(); }
    TEST_CASE("1~4 阶求逆后 A·A⁻¹ = I")   { case_inverse_is_left_inverse(); }
    TEST_CASE("随机 4x4 求逆")            { case_inverse_random_4x4(); }
    TEST_CASE("奇异矩阵与非方阵被拒绝")   { case_inverse_singular(); }
    TEST_CASE("求逆阶数/指针边界防护")    { case_inverse_guard_limits(); }

    return TEST_DONE();
}
