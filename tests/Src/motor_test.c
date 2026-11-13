/**
 ******************************************************************************
 * @file    motor_test.c
 * @brief   电机协议（M3508 / M2006 / GM6020 / 达妙 DM 系列）在环测试
 ******************************************************************************
 * @note    电机协议是"错了就炸机"的一层，所以测试分三类：
 *
 *            1) 线序与槽位：4 个电机的电流挤在一帧 8 字节里，大端、按槽位排列。
 *               错一个字节，就是把 A 电机的电流发给了 B 电机。
 *            2) 量纲闭环：物理量 -> 指令码 -> 解包回来还是原来的物理量。
 *               这条能同时抓住"编码漏限幅""换算系数写反""正负号反了"。
 *            3) 多圈累计：编码器 8191 -> 0 时必须接得上，不能出现 -8192 的跳变。
 *               机械臂/云台的绝对角全靠这个积累，错一次整机零点就废了。
 *
 *          总线用 tests/Src/test_bus.c 里的假 RM_Bus_Send()，帧被原样录下来。
 ******************************************************************************
 */
#include <stdint.h>
#include <string.h>

#include "DM4310.h"
#include "DM4340.h"
#include "DM8009.h"
#include "GM6020.h"
#include "M2006.h"
#include "M3508.h"
#include "test.h"
#include "test_bus.h"

#define PI_F 3.14159265358979f

/* 大端：C620/C610/GM6020 的电流指令都是高字节在前 */
static int16_t be16(const uint8_t *p)
{
    return (int16_t)(((uint16_t)p[0] << 8) | (uint16_t)p[1]);
}

/** @brief 造一帧大疆电机反馈：angle/speed/current/temp */
static void dj_feedback(uint8_t f[8], uint16_t angle, int16_t speed,
                        int16_t current, uint8_t temp)
{
    f[0] = (uint8_t)(angle >> 8);
    f[1] = (uint8_t)angle;
    f[2] = (uint8_t)((uint16_t)speed >> 8);
    f[3] = (uint8_t)speed;
    f[4] = (uint8_t)((uint16_t)current >> 8);
    f[5] = (uint8_t)current;
    f[6] = temp;
    f[7] = 0U;
}

/*==============================================================================
 * 一、M3508
 *============================================================================*/

static void case_m3508_current_frame(void)
{
    const uint8_t expect[8] = { 0x40, 0x00, 0xC0, 0x00, 0x12, 0x34, 0xFF, 0xFE };

    test_bus_reset();
    M3508_Current_Control((void *)0x1234, 0x200, 16384, -16384, 0x1234, -2);

    CHECK_INT(test_bus_count(), 1);
    CHECK(test_bus_last()->handle == (void *)0x1234);   /* 句柄必须透传，不许发错总线 */
    CHECK_INT(test_bus_last()->id, 0x200);
    CHECK_MEM(test_bus_last()->data, expect, 8U);
    CHECK_INT(test_bus_dropped(), 0);
}

static void case_m3508_current_clamp(void)
{
    test_bus_reset();
    /* int16 上限只有 32767，给 40000 会被编译器截断，所以这里用刚好越界一点的量，
       再加上一个远超量程的负值，验证两侧都被夹到 ±16384 */
    M3508_Current_Control(NULL, 0x1FF, 32000, -32000, 16384, -16384);

    CHECK_INT(be16(&test_bus_last()->data[0]), 16384);
    CHECK_INT(be16(&test_bus_last()->data[2]), -16384);
    CHECK_INT(be16(&test_bus_last()->data[4]), 16384);
    CHECK_INT(be16(&test_bus_last()->data[6]), -16384);
}

static void case_m3508_torque_roundtrip(void)
{
    /* 输出轴扭矩 -> 指令码 -> 解包回输出轴扭矩，误差不超过 1 个码值 */
    static const float k_torque[] = { 0.0f, 0.5f, -0.5f, 2.0f, -4.0f, 6.0f };
    const float lsb = M3508_CURRENT_MAPPING * M3508_TQRQUE_CONST_WITHBOX;

    for (unsigned i = 0U; i < sizeof(k_torque) / sizeof(k_torque[0]); i++) {
        M3508_motor_measure_t motor;
        uint8_t feedback[8];

        test_bus_reset();
        M3508_Torque_Control(NULL, 0x200, k_torque[i], 0.0f, 0.0f, 0.0f);

        /* 把发出去的电流码当作电机反馈回来，解包结果必须还原出原扭矩 */
        dj_feedback(feedback, 0U, 0,
                    be16(&test_bus_last()->data[0]), 25U);
        memset(&motor, 0, sizeof(motor));
        M3508_Conversion(&motor, feedback);

        CHECK_NEAR(motor.output_torque, k_torque[i], lsb + 1e-5);
        CHECK_NEAR(motor.torque, k_torque[i] * M3508_TQRQUE_CONST_WITHOUTBOX
                                    / M3508_TQRQUE_CONST_WITHBOX, lsb + 1e-5);
    }
}

static void case_m3508_decode_units(void)
{
    M3508_motor_measure_t motor;
    uint8_t feedback[8];

    dj_feedback(feedback, 100U, -120, 1000, 42U);
    memset(&motor, 0, sizeof(motor));
    M3508_Conversion(&motor, feedback);

    CHECK_INT(motor.angle, 100);
    CHECK_INT(motor.speed_rpm, -120);
    CHECK_INT(motor.real_current, 1000);
    CHECK_INT(motor.temperature, 42);

    /* rpm -> rad/s，转子 -> 输出轴（除以减速比） */
    CHECK_NEAR(motor.speed_rad, -120.0 * 2.0 * PI_F / 60.0, 1e-4);
    CHECK_NEAR(motor.output_speed_rad, motor.speed_rad / M3508_REDUCTION_RATIO, 1e-6);

    /* 上电位置即零点：第一帧的累计角度必须是 0 */
    CHECK_NEAR(motor.total_angle, 0.0, 1e-6);
    CHECK_NEAR(motor.total_angle_rad, 0.0, 1e-6);
    CHECK_NEAR(motor.output_total_angle_rad, 0.0, 1e-6);
    CHECK_INT(motor.offset_angle, 100);
    CHECK_INT(motor.offset_valid, 1);
    CHECK_INT(motor.msg_cnt, 1);
}

static void case_m3508_multi_turn(void)
{
    M3508_motor_measure_t motor;
    uint8_t feedback[8];
    uint16_t angle = 5000U;
    int32_t  expect;

    memset(&motor, 0, sizeof(motor));

    /* 第一帧定零点 */
    dj_feedback(feedback, angle, 0, 0, 30U);
    M3508_Conversion(&motor, feedback);

    /* 正向转 3 圈：每次 +1 码，累计角度必须每一步都恰好 +1，跨 8191->0 时不许跳变 */
    for (int32_t step = 1; step <= 3 * 8192; step++) {
        angle = (uint16_t)((angle + 1U) & 0x1FFFU);
        dj_feedback(feedback, angle, 0, 0, 30U);
        M3508_Conversion(&motor, feedback);

        expect = step;
        if (motor.total_angle != expect) {
            CHECK_INT(motor.total_angle, expect);   /* 只报第一次跳变，避免刷屏 */
            break;
        }
    }
    CHECK_INT(motor.total_angle, 3 * 8192);
    CHECK_INT(motor.round_cnt, 3);

    /* 反向转 1 圈半：同样逐码连续 */
    for (int32_t step = 1; step <= 12288; step++) {
        angle = (uint16_t)((angle + 8191U) & 0x1FFFU);
        dj_feedback(feedback, angle, 0, 0, 30U);
        M3508_Conversion(&motor, feedback);

        expect = 3 * 8192 - step;
        if (motor.total_angle != expect) {
            CHECK_INT(motor.total_angle, expect);
            break;
        }
    }
    CHECK_INT(motor.total_angle, 3 * 8192 - 12288);
    CHECK_INT(motor.round_cnt, 3 - 12288 / 8192);
}

static void case_m3508_msg_count(void)
{
    M3508_motor_measure_t motor;
    uint8_t feedback[8];

    memset(&motor, 0, sizeof(motor));
    dj_feedback(feedback, 0U, 0, 0, 30U);

    /* 上层靠 msg_cnt 变化判断"这一周期有没有新反馈"，必须每帧自增 */
    for (uint8_t i = 1U; i <= 5U; i++) {
        M3508_Conversion(&motor, feedback);
        CHECK_INT(motor.msg_cnt, i);
    }
}

/*==============================================================================
 * 二、M2006
 *============================================================================*/

static void case_m2006(void)
{
    M2006_motor_measure_t motor;
    uint8_t feedback[8];
    const float lsb = M2006_CURRENT_MAPPING * M2006_TQRQUE_CONST_WITHBOX;

    /* 电流范围 ±10000（C610），不是 3508 的 ±16384 */
    test_bus_reset();
    M2006_Current_Control(NULL, 0x200, 20000, -20000, 10000, -10000);
    CHECK_INT(be16(&test_bus_last()->data[0]), 10000);
    CHECK_INT(be16(&test_bus_last()->data[2]), -10000);
    CHECK_INT(be16(&test_bus_last()->data[4]), 10000);
    CHECK_INT(be16(&test_bus_last()->data[6]), -10000);

    /* 扭矩闭环 */
    test_bus_reset();
    M2006_Torque_Control(NULL, 0x1FF, 1.0f, -1.0f, 1.8f, 0.0f);
    CHECK_INT(test_bus_last()->id, 0x1FF);

    dj_feedback(feedback, 0U, 0, be16(&test_bus_last()->data[0]), 40U);
    memset(&motor, 0, sizeof(motor));
    M2006_Conversion(&motor, feedback);
    CHECK_NEAR(motor.output_torque, 1.0, lsb + 1e-5);

    /* 上电零点 */
    CHECK_NEAR(motor.output_total_angle_rad, 0.0, 1e-6);

    /* 多圈连续：从 8100 起正向转两圈。注意必须重置结构体——上一段已经用过这个
       motor，零点/圈数会残留，不重置就不是"上电第一帧"了。 */
    {
        uint16_t angle = 8100U;
        memset(&motor, 0, sizeof(motor));
        dj_feedback(feedback, angle, 0, 0, 40U);
        M2006_Conversion(&motor, feedback);
        CHECK_NEAR(motor.output_total_angle_rad, 0.0, 1e-6);

        for (int32_t step = 1; step <= 2 * 8192; step++) {
            angle = (uint16_t)((angle + 1U) & 0x1FFFU);
            dj_feedback(feedback, angle, 0, 0, 40U);
            M2006_Conversion(&motor, feedback);
            if (motor.total_angle != step) {
                CHECK_INT(motor.total_angle, step);
                break;
            }
        }
        CHECK_INT(motor.total_angle, 2 * 8192);
    }
}

/*==============================================================================
 * 三、GM6020
 *============================================================================*/

static void case_gm6020(void)
{
    GM6020_motor_measure_t motor;
    uint8_t feedback[8];

    test_bus_reset();
    GM6020_Current_Control(NULL, 0x1FF, 16384, -16384, 0x1234, -2);
    CHECK_INT(test_bus_last()->id, 0x1FF);
    CHECK_INT(be16(&test_bus_last()->data[0]), 16384);
    CHECK_INT(be16(&test_bus_last()->data[4]), 0x1234);

    /* 扭矩 -> 电流码：由 GM6020 自己的两个系数决定 */
    test_bus_reset();
    GM6020_Torque_Control(NULL, 0x200, GM6020_MAX_TORQUE, -GM6020_MAX_TORQUE, 0.0f, 0.0f);
    CHECK_INT(test_bus_last()->id, 0x200);
    CHECK_INT(be16(&test_bus_last()->data[0]), 16384);
    CHECK_INT(be16(&test_bus_last()->data[2]), -16384);

    dj_feedback(feedback, 8192U, 120, 2000, 60U);
    memset(&motor, 0, sizeof(motor));
    GM6020_Conversion(&motor, feedback);

    CHECK_INT(motor.angle, 8192);
    CHECK_INT(motor.speed_rpm, 120);
    CHECK_INT(motor.real_current, 2000);
    CHECK_INT(motor.temperature, 60);
    CHECK_NEAR(motor.speed_rad, 120.0 / (60.0 / (2.0 * PI_F)), 1e-4);
    CHECK_NEAR(motor.torque, 2000.0 * GM6020_CURRENT_MAPPING * GM6020_TORQUE_CONST, 1e-6);
    CHECK_NEAR(motor.total_angle, 0.0, 1e-6);      /* 上电零点 */
}

/*==============================================================================
 * 四、达妙 DM 系列（MIT 模式）
 *   三款电机的协议完全一致，只有量程不同，所以用同一套校验跑三遍。
 *   反馈帧和指令帧的字段排布不同（反馈里没有 kp/kd，换成两路温度），
 *   因此这里做"指令帧 -> 反馈帧"的转封，再要求解包结果回到原值。
 *============================================================================*/

typedef struct
{
    const char *name;
    int  (*mit)(void *, uint16_t, float, float, float, float, float);
    void (*convert)(void *, uint8_t[8]);
    void (*enable)(void *, uint16_t);
    void (*disable)(void *, uint16_t);
    void (*set_zero)(void *, uint16_t);
    void (*clear_err)(void *, uint16_t);
    float max_torque;
} dm_api_t;

static int  dm4310_mit(void *h, uint16_t id, float p, float v, float kp, float kd, float t)
{ return DM4310_MIT_Control(h, id, p, v, kp, kd, t); }
static void dm4310_conv(void *pack, uint8_t d[8]) { DM4310_Conversion((DM4310_Pack_t *)pack, d); }
static int  dm4340_mit(void *h, uint16_t id, float p, float v, float kp, float kd, float t)
{ return DM4340_MIT_Control(h, id, p, v, kp, kd, t); }
static void dm4340_conv(void *pack, uint8_t d[8]) { DM4340_Conversion((DM4340_Pack_t *)pack, d); }
static int  dm8009_mit(void *h, uint16_t id, float p, float v, float kp, float kd, float t)
{ return DM8009_MIT_Control(h, id, p, v, kp, kd, t); }
static void dm8009_conv(void *pack, uint8_t d[8]) { DM8009_Conversion((DM8009_Pack_t *)pack, d); }

/** @brief 把 MIT 指令帧转成反馈帧布局（pos16 / vel12 / tor12 / Tmos / Tcoil） */
static void mit_to_feedback(const uint8_t cmd[8], uint8_t fb[8], uint8_t id)
{
    uint16_t pos_code = (uint16_t)(((uint16_t)cmd[0] << 8) | cmd[1]);
    uint16_t vel_code = (uint16_t)(((uint16_t)cmd[2] << 4) | (cmd[3] >> 4));
    uint16_t tor_code = (uint16_t)((((uint16_t)cmd[6] & 0x0FU) << 8) | cmd[7]);

    fb[0] = (uint8_t)(id & 0x0FU);           /* 故障码 0 = 正常 */
    fb[1] = (uint8_t)(pos_code >> 8);
    fb[2] = (uint8_t)pos_code;
    fb[3] = (uint8_t)(vel_code >> 4);
    fb[4] = (uint8_t)(((vel_code & 0x0FU) << 4) | (tor_code >> 8));
    fb[5] = (uint8_t)tor_code;
    fb[6] = 44U;
    fb[7] = 56U;
}

static void case_dm_roundtrip(void)
{
    static const dm_api_t k_apis[] = {
        { "DM4310", dm4310_mit, dm4310_conv, DM4310_Enable, DM4310_Disable,
          DM4310_SetZeroPosition, DM4310_ClearError, 10.0f },
        { "DM4340", dm4340_mit, dm4340_conv, DM4340_Enable, DM4340_Disable,
          DM4340_SetZeroPosition, DM4340_ClearError, 40.0f },
        { "DM8009", dm8009_mit, dm8009_conv, DM8009_Enable, DM8009_Disable,
          DM8009_SetZeroPosition, DM8009_ClearError, 40.0f },
    };
    static const float k_pos[] = { 0.0f, 1.0f, -1.0f, 3.0f, -3.0f };
    static const float k_vel[] = { 0.0f, 5.0f, -5.0f, 29.0f };

    for (unsigned a = 0U; a < sizeof(k_apis) / sizeof(k_apis[0]); a++) {
        const dm_api_t *api = &k_apis[a];

        for (unsigned p = 0U; p < sizeof(k_pos) / sizeof(k_pos[0]); p++) {
            for (unsigned v = 0U; v < sizeof(k_vel) / sizeof(k_vel[0]); v++) {
                uint8_t cmd[8];
                uint8_t fb[8];
                union { DM4310_Pack_t a; DM4340_Pack_t b; DM8009_Pack_t c; } pack;

                test_bus_reset();
                CHECK_INT(api->mit(NULL, 0x05U, k_pos[p], k_vel[v], 120.0f, 2.0f, 1.5f), 0);
                memcpy(cmd, test_bus_last()->data, 8U);
                CHECK_INT(test_bus_last()->id, 0x05);

                memset(&pack, 0, sizeof(pack));
                mit_to_feedback(cmd, fb, 5U);
                api->convert(&pack, fb);

                /* 位置 16 bit / 2π，速度 12 bit / 60，扭矩 12 bit / 全量程。
                   三段都是同一个线性量化器，误差上界就是 1 个码值。 */
                CHECK_NEAR(pack.a.Pos, k_pos[p], 2.0 * PI_F / 65535.0);
                CHECK_NEAR(pack.a.Vel, k_vel[v], 60.0 / 4095.0 + 1e-4);
                CHECK_NEAR(pack.a.Tor, 1.5, 0.02);
                CHECK_NEAR(pack.a.Tmos, 44.0, 1e-6);
                CHECK_NEAR(pack.a.Tcoil, 56.0, 1e-6);
                CHECK_INT(pack.a.ID, 5);
                CHECK_INT(pack.a.Error, 0);
            }
        }
    }
}

static void case_dm_command_bytes(void)
{
    static const uint8_t k_expect[4] = { 0xFCU, 0xFDU, 0xFEU, 0xFBU };

    for (unsigned i = 0U; i < 4U; i++) {
        test_bus_reset();
        switch (i) {
        case 0U: DM4310_Enable(NULL, 0x12U);          break;
        case 1U: DM4310_Disable(NULL, 0x12U);         break;
        case 2U: DM4310_SetZeroPosition(NULL, 0x12U); break;
        default: DM4310_ClearError(NULL, 0x12U);      break;
        }

        CHECK_INT(test_bus_count(), 1);
        CHECK_INT(test_bus_last()->id, 0x12);
        /* 前 7 字节固定 0xFF，第 8 字节是命令 */
        for (unsigned k = 0U; k < 7U; k++) {
            CHECK_INT(test_bus_last()->data[k], 0xFF);
        }
        CHECK_INT(test_bus_last()->data[7], k_expect[i]);
    }
}

static void case_dm_saturation_and_error(void)
{
    static const uint8_t k_all_ff[8] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

    test_bus_reset();
    /* 位置给到 ±5 rad：超出 ±π 必须被夹住，码值只能落在两端 */
    CHECK_INT(DM4310_MIT_Control(NULL, 0x01U, 5.0f, 300.0f, 9999.0f, 999.0f, 9999.0f), 0);
    CHECK_MEM(test_bus_last()->data, k_all_ff, 8U);

    test_bus_reset();
    CHECK_INT(DM4310_MIT_Control(NULL, 0x01U, -5.0f, -300.0f, -1.0f, -1.0f, -9999.0f), 0);
    CHECK_INT(test_bus_last()->data[0], 0x00);
    CHECK_INT(test_bus_last()->data[1], 0x00);

    /* 总线发送失败：返回值必须原样透传，上层才能据此报错 */
    test_bus_reset();
    test_bus_set_result(-7);
    CHECK_INT(DM4310_MIT_Control(NULL, 0x01U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), -7);
    test_bus_set_result(0);
}

static void case_dm_multi_turn(void)
{
    DM4310_Pack_t pack;
    uint8_t cmd[8];
    uint8_t fb[8];

    memset(&pack, 0, sizeof(pack));

    /* 3.0 rad -> -3.0 rad：越过 +π 边界，圈数 +1，累计角度连续 */
    test_bus_reset();
    (void)DM4310_MIT_Control(NULL, 0x01U, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    memcpy(cmd, test_bus_last()->data, 8U);
    mit_to_feedback(cmd, fb, 1U);
    DM4310_Conversion(&pack, fb);
    CHECK_NEAR(pack.Pos, 3.0, 1e-4);
    CHECK_INT(pack.cnt, 0);
    CHECK_NEAR(pack.Pos_Total, 3.0, 1e-4);

    test_bus_reset();
    (void)DM4310_MIT_Control(NULL, 0x01U, -3.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    memcpy(cmd, test_bus_last()->data, 8U);
    mit_to_feedback(cmd, fb, 1U);
    DM4310_Conversion(&pack, fb);
    CHECK_INT(pack.cnt, 1);
    CHECK_NEAR(pack.Pos_Total, -3.0 + 2.0 * PI_F, 1e-4);

    /* 再往回转一圈：圈数回到 0 */
    test_bus_reset();
    (void)DM4310_MIT_Control(NULL, 0x01U, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    memcpy(cmd, test_bus_last()->data, 8U);
    mit_to_feedback(cmd, fb, 1U);
    DM4310_Conversion(&pack, fb);
    CHECK_INT(pack.cnt, 0);
    CHECK_NEAR(pack.Pos_Total, 3.0, 1e-4);
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("motor protocol (M3508/M2006/GM6020/DM)");

    TEST_CASE("M3508 电流帧线序与句柄透传") { case_m3508_current_frame(); }
    TEST_CASE("M3508 电流限幅")             { case_m3508_current_clamp(); }
    TEST_CASE("M3508 扭矩闭环")             { case_m3508_torque_roundtrip(); }
    TEST_CASE("M3508 解包量纲与上电零点")   { case_m3508_decode_units(); }
    TEST_CASE("M3508 多圈累计连续")         { case_m3508_multi_turn(); }
    TEST_CASE("M3508 报文计数")             { case_m3508_msg_count(); }
    TEST_CASE("M2006 电流范围/扭矩/多圈")   { case_m2006(); }
    TEST_CASE("GM6020 电流/扭矩/解包")      { case_gm6020(); }
    TEST_CASE("DM 系列 MIT 指令-反馈闭环")  { case_dm_roundtrip(); }
    TEST_CASE("DM 指令字节与总线错误透传")  { case_dm_command_bytes(); }
    TEST_CASE("DM 限幅与发送失败")          { case_dm_saturation_and_error(); }
    TEST_CASE("DM 多圈累计")                { case_dm_multi_turn(); }

    return TEST_DONE();
}
