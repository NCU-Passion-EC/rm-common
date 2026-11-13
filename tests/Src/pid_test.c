/**
 ******************************************************************************
 * @file    pid_test.c
 * @brief   PID（pid.c）在环测试
 ******************************************************************************
 * @note    原来的 pid 测试只做了一件事：把 PID 接到一个 1/s 的对象上跑阶跃，
 *          看超调和调节时间。这只能证明"参数凑合能用"，证明不了实现是对的——
 *          积分限幅失效、微分项符号反了、死区不生效，这种"能跑起来但行为错"
 *          的问题它一个都抓不到。
 *
 *          这里改成两层：
 *            第一层：单步对拍。给定上一拍状态，手算这一拍应该输出多少，逐项核对
 *                    （P / I / D 及 D 的一阶低通、限幅、死区）。
 *            第二层：闭环行为。阶跃响应看积分饱和、稳态误差、是否收敛。
 ******************************************************************************
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pid.h"
#include "test.h"

/* 微分项的一阶低通系数（与 pid.c 里的 0.6 对应：dout = 0.4*上次 + 0.6*本次） */
#define D_LPF_ALPHA 0.6f

static void pid_reset(pid_t *pid, uint8_t mode, float max_out, float max_iout,
                      float kp, float ki, float kd)
{
    memset(pid, 0, sizeof(*pid));
    PID_Param_Init(pid, mode, max_out, max_iout, kp, ki, kd);
}

/*==============================================================================
 * 一、单步对拍
 *============================================================================*/

static void case_position_terms(void)
{
    pid_t pid;
    float out;

    pid_reset(&pid, POSITION_PID, 1000.0f, 1000.0f, 2.0f, 0.0f, 0.0f);

    /* 只有 P：误差 10 -> 20 */
    out = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(out, 20.0, 1e-6);
    CHECK_NEAR(pid.pout, 20.0, 1e-6);
    CHECK_NEAR(pid.iout, 0.0, 1e-6);
    CHECK_NEAR(pid.dout, 0.0, 1e-6);

    /* 误差反向：输出跟着反向（符号错是最常见的抄错） */
    out = PID_Calc(&pid, 100.0f, 90.0f);
    CHECK_NEAR(out, -20.0, 1e-6);
}

static void case_derivative_lowpass(void)
{
    pid_t pid;
    float first;
    float second;
    float third;

    pid_reset(&pid, POSITION_PID, 1000.0f, 1000.0f, 0.0f, 0.0f, 1.0f);

    /* 第一拍：误差 0 -> 10，微分原始值 = 1*(10-0) = 10，经低通只剩 0.6*10 */
    first = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(first, 10.0 * D_LPF_ALPHA, 1e-6);

    /* 第二拍误差不变：微分原始值 0，输出只剩上一拍滤波值的 0.4 */
    second = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(second, first * (1.0f - D_LPF_ALPHA), 1e-6);

    /* 第三拍继续衰减：0.24 -> 0.096 */
    third = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(third, first * (1.0f - D_LPF_ALPHA) * (1.0f - D_LPF_ALPHA), 1e-6);
}

static void case_integral_clamp(void)
{
    pid_t pid;
    float out = 0.0f;
    int   saturated_at = -1;

    /* 积分限幅 5，误差恒为 10，Ki=1：每拍 +10，两拍就会顶到限幅 */
    pid_reset(&pid, POSITION_PID, 12.0f, 5.0f, 1.0f, 1.0f, 0.0f);

    for (int i = 0; i < 20; i++) {
        out = PID_Calc(&pid, 0.0f, 10.0f);
        if (saturated_at < 0 && pid.iout >= 5.0f) {
            saturated_at = i;
        }
    }

    CHECK_NEAR(pid.iout, 5.0, 1e-6);      /* 积分被夹住，不会无限增长 */
    CHECK_NEAR(out, 12.0, 1e-6);          /* 输出被 max_out 夹住 */
    CHECK_INT(saturated_at >= 0, 1);

    /* 误差反向时积分必须能退出来，否则就是"积分锁死" */
    for (int i = 0; i < 10; i++) {
        out = PID_Calc(&pid, 0.0f, -10.0f);
    }
    CHECK_NEAR(pid.iout, -5.0, 1e-6);
    CHECK_NEAR(out, -12.0, 1e-6);
}

static void case_deadband_and_max_error(void)
{
    pid_t pid;
    float out;

    /* 死区内：输出 0，而且不许累积积分（否则会在死区里偷偷攒出一坨输出） */
    pid_reset(&pid, POSITION_PID, 100.0f, 100.0f, 10.0f, 10.0f, 0.0f);
    pid.deadband = 5.0f;

    out = PID_Calc(&pid, 100.0f, 103.0f);   /* 误差 3 < 5 */
    CHECK_NEAR(out, 0.0, 1e-6);
    CHECK_NEAR(pid.iout, 0.0, 1e-6);

    out = PID_Calc(&pid, 100.0f, 110.0f);   /* 误差 10 > 5，正常工作 */
    CHECK_NEAR(out, 100.0, 1e-6);
    CHECK_NEAR(pid.iout, 100.0, 1e-6);

    /* 误差突变超过 max_err：认定测量异常，本拍输出 0 而不是打满 */
    pid_reset(&pid, POSITION_PID, 100.0f, 100.0f, 10.0f, 10.0f, 0.0f);
    pid.max_err = 50.0f;

    out = PID_Calc(&pid, 0.0f, 1000.0f);    /* 误差 1000 > 50 */
    CHECK_NEAR(out, 0.0, 1e-6);
    CHECK_NEAR(pid.iout, 0.0, 1e-6);
}

static void case_delta_mode(void)
{
    pid_t pid;
    float out;

    pid_reset(&pid, DELTA_PID, 1000.0f, 1000.0f, 1.0f, 0.0f, 0.0f);

    /* 增量式：第一拍偏差 10，输出 10；第二拍偏差仍是 10，增量 0，输出保持 */
    out = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(out, 10.0, 1e-6);

    out = PID_Calc(&pid, 0.0f, 10.0f);
    CHECK_NEAR(out, 10.0, 1e-6);

    /* 误差收敛到 0：增量转负，输出开始回退 */
    out = PID_Calc(&pid, 5.0f, 10.0f);
    CHECK_NEAR(out, 5.0, 1e-6);

    out = PID_Calc(&pid, 10.0f, 10.0f);
    CHECK_NEAR(out, 0.0, 1e-6);

    /* 增量式同样受输出限幅约束 */
    pid_reset(&pid, DELTA_PID, 3.0f, 1000.0f, 1.0f, 0.0f, 0.0f);
    for (int i = 0; i < 10; i++) {
        out = PID_Calc(&pid, 0.0f, 100.0f);
    }
    CHECK_NEAR(out, 3.0, 1e-6);
}

static void case_clear(void)
{
    pid_t pid;

    pid_reset(&pid, POSITION_PID, 100.0f, 100.0f, 1.0f, 1.0f, 1.0f);
    (void)PID_Calc(&pid, 0.0f, 10.0f);

    PID_Clear(&pid);
    CHECK_NEAR(pid.pos_out, 0.0, 1e-9);
    CHECK_NEAR(pid.iout, 0.0, 1e-9);
    CHECK_NEAR(pid.err[NOW], 0.0, 1e-9);
    CHECK_NEAR(pid.err[LAST], 0.0, 1e-9);

    /* 清空后第一拍等同于重新启动：没有历史微分冲击，
       输出 = Kp*e + Ki*e + 0.6*Kd*e（Kp/Ki/Kd 都是 1，e = 10） */
    CHECK_NEAR(PID_Calc(&pid, 0.0f, 10.0f), 10.0 + 10.0 + 10.0 * D_LPF_ALPHA, 1e-5);

    /* 空指针保护 */
    CHECK_NEAR(PID_Calc(NULL, 0.0f, 1.0f), 0.0, 1e-9);
    PID_Clear(NULL);
    PID_Param_Init(NULL, POSITION_PID, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
    CHECK(1);   /* 只要没崩就算过 */
}

/*==============================================================================
 * 二、改进式（PID_Improve_Calc）
 *============================================================================*/

static void case_improved_feedforward(void)
{
    pid_t pid;

    /* 只留前馈：阶跃瞬间就应该给出 Kf * 设定值变化量，靠它抵消对象的惯性 */
    memset(&pid, 0, sizeof(pid));
    PID_Improve_Param_Init(&pid, 1000.0f, 0.0f,
                           2.0f,   /* Kf */
                           0.0f,   /* Kp */
                           0.0f,   /* Ki */
                           0.0f);  /* Kd */

    CHECK_NEAR(PID_Improve_Calc(&pid, 0.0f, 0.0f, 10.0f), 20.0, 1e-6);

    /* 设定值不变时前馈归零 */
    CHECK_NEAR(PID_Improve_Calc(&pid, 0.0f, 0.0f, 10.0f), 0.0, 1e-6);
}

static void case_improved_derivative_on_measurement(void)
{
    pid_t pid;

    /* 微分作用在测量上（dout = -Kd * d_get），设定值阶跃时不应产生微分冲击 */
    memset(&pid, 0, sizeof(pid));
    PID_Improve_Param_Init(&pid, 1000.0f, 100.0f,
                           0.0f,   /* Kf */
                           0.0f,   /* Kp */
                           0.0f,   /* Ki */
                           5.0f);  /* Kd */

    CHECK_NEAR(PID_Improve_Calc(&pid, 0.0f, 0.0f, 100.0f), 0.0, 1e-6);

    /* 测量真的在动时才有阻尼项，且方向与运动相反 */
    CHECK_NEAR(PID_Improve_Calc(&pid, 0.0f, 2.0f, 100.0f), -10.0, 1e-6);
}

/*==============================================================================
 * 三、闭环行为
 *============================================================================*/

typedef struct
{
    float overshoot_pct;
    float settle_time_s;
    float ss_error;
    float max_out_hold_s;     /* 连续饱和时长，用来发现积分饱和 */
} step_metrics_t;

/** @brief 位置环 + 一阶积分对象（速度环理想），跑一次阶跃并统计指标 */
static step_metrics_t simulate_step(float kp, float ki, float kd,
                                    float max_out, float max_iout,
                                    float target)
{
    pid_t   pid;
    float   theta = 0.0f;
    float   hist[4000];
    const float dt = 0.001f;
    const int   steps = 2000;
    float   ss = 0.0f;
    step_metrics_t m;
    int     hold = 0;

    pid_reset(&pid, POSITION_PID, max_out, max_iout, kp, ki, kd);

    m.max_out_hold_s = 0.0f;

    for (int i = 0; i < steps; i++) {
        float u = PID_Calc(&pid, theta, target);
        theta += u * dt;
        hist[i] = theta;

        if (fabsf(u) >= max_out - 1e-4f) {
            hold++;
            if (hold * dt > m.max_out_hold_s) {
                m.max_out_hold_s = hold * dt;
            }
        } else {
            hold = 0;
        }
    }

    /* 稳态取最后 10% 的平均 */
    for (int i = steps - steps / 10; i < steps; i++) {
        ss += hist[i];
    }
    ss /= (float)(steps / 10);

    m.ss_error = fabsf(target - ss);

    {
        float peak = hist[0];
        for (int i = 0; i < steps; i++) {
            if (hist[i] > peak) {
                peak = hist[i];
            }
        }
        m.overshoot_pct = (peak > ss) ? (peak - ss) / ss * 100.0f : 0.0f;
    }

    {
        float band = 0.02f * ss;
        int   settle = 0;
        for (int i = steps - 1; i >= 0; i--) {
            if (fabsf(hist[i] - ss) > band) {
                settle = i + 1;
                break;
            }
        }
        m.settle_time_s = settle * dt;
    }

    return m;
}

static void case_step_response(void)
{
    step_metrics_t m = simulate_step(20.0f, 20.0f, 1.0f, 10.0f, 5.0f, 1.0f);

    printf("        阶跃: 超调 %.1f%%  调节 %.3fs  稳态误差 %.5f  饱和 %.3fs\n",
           (double)m.overshoot_pct, (double)m.settle_time_s,
           (double)m.ss_error, (double)m.max_out_hold_s);

    CHECK_NEAR(m.ss_error, 0.0, 0.01);            /* 有积分，稳态误差必须收敛到 0 附近 */
    CHECK(m.overshoot_pct < 50.0);                /* 不能振得像开关一样 */
    CHECK(m.settle_time_s < 1.0);                 /* 1s 内进 2% 带 */
    CHECK(m.max_out_hold_s < 0.2);                /* 不许长时间顶在限幅上（积分饱和） */
}

static void case_step_response_no_saturation(void)
{
    /* 限幅充裕 + 积分上限收得紧：输出全程不该撞 max_out，
       稳态误差仍然要被积分吃掉。 */
    step_metrics_t m = simulate_step(5.0f, 5.0f, 0.5f, 100.0f, 20.0f, 2.0f);

    printf("        阶跃: 超调 %.1f%%  调节 %.3fs  稳态误差 %.5f  饱和 %.3fs\n",
           (double)m.overshoot_pct, (double)m.settle_time_s,
           (double)m.ss_error, (double)m.max_out_hold_s);

    CHECK_NEAR(m.ss_error, 0.0, 0.02);
    CHECK(m.max_out_hold_s < 0.002);              /* 基本没有饱和 */
    CHECK(m.overshoot_pct < 50.0);
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("pid (位置式/增量式/改进式 + 闭环)");

    TEST_CASE("位置式 P 项与符号")            { case_position_terms(); }
    TEST_CASE("微分项一阶低通衰减")           { case_derivative_lowpass(); }
    TEST_CASE("积分限幅与退饱和")             { case_integral_clamp(); }
    TEST_CASE("死区与异常误差保护")           { case_deadband_and_max_error(); }
    TEST_CASE("增量式累加与限幅")             { case_delta_mode(); }
    TEST_CASE("PID_Clear 与空指针")           { case_clear(); }
    TEST_CASE("改进式前馈")                   { case_improved_feedforward(); }
    TEST_CASE("改进式微分作用于测量")         { case_improved_derivative_on_measurement(); }
    TEST_CASE("闭环阶跃响应（饱和工况）")     { case_step_response(); }
    TEST_CASE("闭环阶跃响应（不限幅）")       { case_step_response_no_saturation(); }

    return TEST_DONE();
}
