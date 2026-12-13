/**
 ******************************************************************************
 * @file    user_lib_test.c
 * @brief   通用工具（user_lib.c）在环测试：开方、斜坡、限幅、最小二乘
 ******************************************************************************
 * @note    这些都是"到处都在用"的小函数，正因如此，一个符号或边界写错会
 *          在整车各处随机炸，而且极难定位。这里按"数学定义"验，不按"当前输出"验。
 ******************************************************************************
 */
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "test.h"
#include "user_lib.h"

/*==============================================================================
 * 一、快速开方
 *============================================================================*/

static void case_sqrt(void)
{
    static const float k_values[] = { 1e-4f, 0.01f, 0.25f, 1.0f, 2.0f, 9.0f, 100.0f, 12345.0f };

    for (unsigned i = 0U; i < sizeof(k_values) / sizeof(k_values[0]); i++) {
        float x = k_values[i];
        float got = Sqrt(x);
        float want = sqrtf(x);

        CHECK_NEAR(got, want, want * 2e-3f + 1e-6f);      /* 相对误差 0.2% 以内 */
        CHECK(got > 0.0f);
    }

    /* 边界：0 与负数都返回 0，不许返回 NaN/负数 */
    CHECK_NEAR(Sqrt(0.0f), 0.0, 1e-9);
    CHECK_NEAR(Sqrt(-1.0f), 0.0, 1e-9);
    CHECK_NEAR(Sqrt(-1e6f), 0.0, 1e-9);
}

/*==============================================================================
 * 二、斜坡函数
 *============================================================================*/

static void case_ramp(void)
{
    ramp_function_source_t ramp;
    float out = 0.0f;

    ramp_init(&ramp, 0.001f, 10.0f, -5.0f);
    CHECK_NEAR(ramp.out, 0.0, 1e-9);

    /* 输入是"每秒增量"，周期 1ms、输入 100/s -> 每拍 0.1 */
    out = ramp_calc(&ramp, 100.0f);
    CHECK_NEAR(out, 0.1, 1e-6);

    for (int i = 0; i < 99; i++) {
        out = ramp_calc(&ramp, 100.0f);
    }
    CHECK_NEAR(out, 10.0, 1e-5);          /* 100 拍正好到上限 */

    /* 继续往上推：必须停在 max_value，不许越界 */
    for (int i = 0; i < 100; i++) {
        out = ramp_calc(&ramp, 100.0f);
    }
    CHECK_NEAR(out, 10.0, 1e-5);

    /* 反向：斜率变号后向下走，并在下限停住 */
    for (int i = 0; i < 1000; i++) {
        out = ramp_calc(&ramp, -100.0f);
    }
    CHECK_NEAR(out, -5.0, 1e-5);
}

/*==============================================================================
 * 三、逐点小工具
 *============================================================================*/

static void case_scalar_helpers(void)
{
    /* 绝对值限幅 */
    CHECK_NEAR(abs_limit(5.0f, 3.0f), 3.0, 1e-9);
    CHECK_NEAR(abs_limit(-5.0f, 3.0f), -3.0, 1e-9);
    CHECK_NEAR(abs_limit(2.0f, 3.0f), 2.0, 1e-9);

    /* 符号：0 视为正 */
    CHECK_NEAR(sign(2.5f), 1.0, 1e-9);
    CHECK_NEAR(sign(-2.5f), -1.0, 1e-9);
    CHECK_NEAR(sign(0.0f), 1.0, 1e-9);

    /* 死区：区间内清零，区间外原样 */
    CHECK_NEAR(float_deadband(3.0f, -5.0f, 5.0f), 0.0, 1e-9);
    CHECK_NEAR(float_deadband(6.0f, -5.0f, 5.0f), 6.0, 1e-9);
    CHECK_NEAR(float_deadband(-6.0f, -5.0f, 5.0f), -6.0, 1e-9);
    CHECK_INT(int16_deadline(3, -5, 5), 0);
    CHECK_INT(int16_deadline(6, -5, 5), 6);

    /* 限幅 */
    CHECK_NEAR(float_constrain(15.0f, -10.0f, 10.0f), 10.0, 1e-9);
    CHECK_NEAR(float_constrain(-15.0f, -10.0f, 10.0f), -10.0, 1e-9);
    CHECK_NEAR(float_constrain(0.5f, -10.0f, 10.0f), 0.5, 1e-9);
    CHECK_INT(int16_constrain(30000, -100, 100), 100);
    CHECK_INT(int16_constrain(-30000, -100, 100), -100);

    /* 循环限幅：把角度折回区间内 */
    CHECK_NEAR(loop_float_constrain(190.0f, -180.0f, 180.0f), -170.0, 1e-4);
    CHECK_NEAR(loop_float_constrain(-190.0f, -180.0f, 180.0f), 170.0, 1e-4);
    /* 540 折一次就是 180（落在边界上，函数保留 +180 而不是 -180，两者等价） */
    CHECK_NEAR(loop_float_constrain(540.0f, -180.0f, 180.0f), 180.0, 1e-4);
    CHECK_NEAR(loop_float_constrain(900.0f, -180.0f, 180.0f), 180.0, 1e-4);
    CHECK_NEAR(loop_float_constrain(30.0f, -180.0f, 180.0f), 30.0, 1e-4);

    /* 角度格式化 */
    CHECK_NEAR(theta_format(400.0f), 40.0, 1e-4);
    CHECK_NEAR(theta_format(-400.0f), -40.0, 1e-4);
    CHECK_NEAR(theta_format(90.0f), 90.0, 1e-6);

    /* 取整：正数四舍五入 */
    CHECK_INT(float_rounding(1.4f), 1);
    CHECK_INT(float_rounding(1.5f), 1);      /* 0.5 不进位，是 >0.5 才进位 */
    CHECK_INT(float_rounding(1.6f), 2);
    /* 已知行为：负数向零截断（-1.6 -> -1），与物理上的四舍五入不对称。
       如果将来改成对称取整，请同步更新这条断言。 */
    CHECK_INT(float_rounding(-1.6f), -1);
}

static void case_macros(void)
{
    float v;

    /* 限幅宏：注意它把两端都写成"取等即赋值"，边界值行为要清楚 */
    v = 15.0f;  VAL_LIMIT(v, -10.0f, 10.0f);  CHECK_NEAR(v, 10.0, 1e-9);
    v = -15.0f; VAL_LIMIT(v, -10.0f, 10.0f);  CHECK_NEAR(v, -10.0, 1e-9);
    v = 0.0f;   VAL_LIMIT(v, -10.0f, 10.0f);  CHECK_NEAR(v, 0.0, 1e-9);

    CHECK_NEAR(VAL_MIN(3.0f, -2.0f), -2.0, 1e-9);
    CHECK_NEAR(VAL_MAX(3.0f, -2.0f), 3.0, 1e-9);

    /* ±180 折叠 */
    {
        float a = 200.0f;
        ANGLE_LIMIT_360_TO_180(a);
        CHECK_NEAR(a, -160.0, 1e-6);
        a = 90.0f;
        ANGLE_LIMIT_360_TO_180(a);
        CHECK_NEAR(a, 90.0, 1e-6);
    }
}

/*==============================================================================
 * 四、最小二乘（OLS）：拟合斜率 / 平滑 / 微分
 *============================================================================*/

static void case_ols(void)
{
    Ordinary_Least_Squares_t ols;
    const float deltax = 0.001f;
    float last = 0.0f;

    /* OLS_Init 会 malloc 两块缓冲，指针存在结构体里。先清零是为了让
       "未 Init 就 Deinit" 这种误用也落在可控状态（free(NULL) 安全）。 */
    memset(&ols, 0, sizeof(ols));

    /* y = 3t + 5，喂满一个窗口后斜率必须是 3 */
    CHECK_INT(OLS_Init(&ols, 8U), OLS_OK);
    CHECK_INT(ols.Order, 8);

    for (int i = 0; i <= 8; i++) {
        last = 3.0f * (float)i * deltax + 5.0f;
        OLS_Update(&ols, deltax, last);
    }

    /* 斜率按"每单位 x"计算，x 就是 deltax 的累加 */
    CHECK_NEAR(ols.k, 3.0, 0.01);

    /* 平滑输出应当接近最新样本 */
    CHECK_NEAR(OLS_Smooth(&ols, deltax, last), last, 0.01);
    CHECK_NEAR(Get_OLS_Smooth(&ols), last, 0.01);

    /* 微分接口同样给出斜率 */
    for (int i = 9; i <= 16; i++) {
        last = 3.0f * (float)i * deltax + 5.0f;
        (void)OLS_Derivative(&ols, deltax, last);
    }
    CHECK_NEAR(Get_OLS_Derivative(&ols), 3.0, 0.01);

    /* 常数信号：斜率必须收敛到 0（这条能抓住"残差没清零"的实现错误）。
       同一对象再次 Init 之前必须先 Deinit：OLS_Init 会无条件 malloc，
       直接再 Init 会把上一组缓冲的指针覆盖掉，内存再也回收不回来——
       CI 的 make sanitize 正是靠 LeakSanitizer 把这种泄漏抓出来的。 */
    OLS_Deinit(&ols);
    CHECK_INT(ols.x == NULL, 1);
    CHECK_INT(ols.y == NULL, 1);
    CHECK_INT(OLS_Init(&ols, 8U), OLS_OK);
    for (int i = 0; i <= 16; i++) {
        (void)OLS_Derivative(&ols, deltax, 42.0f);
    }
    CHECK_NEAR(Get_OLS_Derivative(&ols), 0.0, 0.01);
    /* 注意 OLS_Derivative 只算斜率、不更新截距，所以平滑值要通过 OLS_Smooth 取 */
    CHECK_NEAR(OLS_Smooth(&ols, deltax, 42.0f), 42.0, 0.05);

    OLS_Deinit(&ols);

    /* Deinit 必须幂等：重复调用（free(NULL)）不应崩，也不应二次释放 */
    OLS_Deinit(&ols);
    OLS_Deinit(&ols);
    CHECK_INT(ols.x == NULL, 1);
    CHECK_INT(ols.y == NULL, 1);
}

static void case_ols_init_failure(void)
{
    /* OLS_Init 现在返回错误码：调用方必须能区分"参数非法"与"分配失败"，
       失败后对象应处于可安全 Deinit / 重新 Init 的一致状态。 */
    Ordinary_Least_Squares_t ols;
    memset(&ols, 0, sizeof(ols));

    /* 空指针 / order=0：参数非法，不改动对象 */
    CHECK_INT(OLS_Init(NULL, 8U), OLS_ERR_ARG);
    CHECK_INT(OLS_Init(&ols, 0U), OLS_ERR_ARG);

    /* 正常路径仍返回成功 */
    CHECK_INT(OLS_Init(&ols, 4U), OLS_OK);
    CHECK_INT(ols.Order, 4);
    CHECK(ols.x != NULL);
    CHECK(ols.y != NULL);
    OLS_Deinit(&ols);
    CHECK_INT(ols.x == NULL, 1);
    CHECK_INT(ols.y == NULL, 1);
}

int main(void)
{
    TEST_SUITE("user_lib (开方/斜坡/限幅/OLS)");

    TEST_CASE("快速开方精度与边界")   { case_sqrt(); }
    TEST_CASE("斜坡速率与限幅")       { case_ramp(); }
    TEST_CASE("逐点小工具")           { case_scalar_helpers(); }
    TEST_CASE("限幅宏")               { case_macros(); }
    TEST_CASE("最小二乘拟合/平滑/微分") { case_ols(); }
    TEST_CASE("OLS 初始化失败语义")   { case_ols_init_failure(); }

    return TEST_DONE();
}
