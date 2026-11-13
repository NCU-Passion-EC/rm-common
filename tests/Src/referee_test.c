/**
 ******************************************************************************
 * @file    referee_test.c
 * @brief   裁判系统串口协议（rm_referee_protocol）在环测试
 ******************************************************************************
 * @note    这一层是整个公共仓最容易"静默出错"的地方：
 *          帧头和 CRC 都对、字节数也对，但字段错位 1 个字节，
 *          场上表现就是血量、热量、坐标全是乱数，而且看不出来。
 *
 *          所以本文件刻意不"用被测代码验证被测代码"，而是：
 *            1) CRC 用逐位参考实现对拍（不看查表表，自己算一遍）；
 *            2) 组帧用测试自己的 builder（自己算 CRC）去比对 RM_Frame_Pack，
 *               两者逐字节一致才算过；
 *            3) 解包走"真实路径"：字节流 -> Parser -> 快照，
 *               再用 32 条命令各自的快照成员与原始数据段逐字节比对。
 *
 *          外加串口上真正会遇到的场景：分片、连帧、噪声、假帧头、
 *          坏 CRC、超长帧、缓冲区塞满、随机 fuzz。
 ******************************************************************************
 */
#include <stdint.h>
#include <string.h>

#include "rm_referee_protocol.h"
#include "test.h"

/*==============================================================================
 * 一、与实现无关的参考算法（对拍用）
 *============================================================================*/

/** @brief 逐位 CRC8：G(x)=x^8+x^5+x^4+1（反射 0x8C），初值 0xFF */
static uint8_t ref_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFU;
    size_t  i;
    uint8_t bit;

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            crc = ((crc & 0x01U) != 0U) ? (uint8_t)((crc >> 1U) ^ 0x8CU)
                                        : (uint8_t)(crc >> 1U);
        }
    }
    return crc;
}

/** @brief 逐位 CRC16：G(x)=x^16+x^12+x^5+1（反射 0x8408），初值 0xFFFF */
static uint16_t ref_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFU;
    size_t   i;
    uint8_t  bit;

    for (i = 0U; i < len; i++) {
        crc ^= data[i];
        for (bit = 0U; bit < 8U; bit++) {
            crc = ((crc & 0x0001U) != 0U) ? (uint16_t)((crc >> 1U) ^ 0x8408U)
                                          : (uint16_t)(crc >> 1U);
        }
    }
    return crc;
}

/** @brief 按协议字节布局自己组一帧（CRC 也自己算），作为黄金参考 */
static uint16_t ref_build_frame(uint8_t *out, uint16_t cmd_id,
                                const uint8_t *data, uint16_t data_len,
                                uint8_t seq)
{
    uint16_t total = (uint16_t)(data_len + 9U);
    uint16_t crc;

    out[0] = 0xA5U;
    out[1] = (uint8_t)(data_len & 0xFFU);
    out[2] = (uint8_t)((data_len >> 8) & 0xFFU);
    out[3] = seq;
    out[4] = ref_crc8(out, 4U);
    out[5] = (uint8_t)(cmd_id & 0xFFU);
    out[6] = (uint8_t)((cmd_id >> 8) & 0xFFU);

    if (data_len != 0U) {
        memcpy(&out[7], data, data_len);
    }

    crc = ref_crc16(out, (size_t)(total - 2U));
    out[total - 2U] = (uint8_t)(crc & 0xFFU);   /* 低字节在前 */
    out[total - 1U] = (uint8_t)((crc >> 8) & 0xFFU);
    return total;
}

/** @brief 用固定公式填一段数据段，保证每个命令码的内容都不一样且可复现 */
static void fill_pattern(uint8_t *buf, uint16_t len, uint8_t seed)
{
    uint16_t i;

    for (i = 0U; i < len; i++) {
        buf[i] = (uint8_t)((i * 37U + seed * 11U + 0x5AU) & 0xFFU);
    }
}

static uint16_t s16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/*==============================================================================
 * 二、CRC 一致性
 *============================================================================*/

static void case_crc_matches_reference(void)
{
    uint8_t  buf[300];
    unsigned round;
    size_t   len;

    test_rand_reset(0xC0FFEEU);

    for (round = 0U; round < 64U; round++) {
        len = (size_t)test_rand_range(0U, (uint32_t)sizeof(buf));
        for (size_t i = 0U; i < len; i++) {
            buf[i] = (uint8_t)test_rand_next();
        }

        CHECK_INT(RM_CRC8_Get(buf, (uint32_t)len), ref_crc8(buf, len));
        CHECK_INT(RM_CRC16_Get(buf, (uint32_t)len), ref_crc16(buf, len));
    }

    /* 空数据：CRC8 应是初值 0xFF，CRC16 应是初值 0xFFFF */
    CHECK_INT(RM_CRC8_Get(buf, 0U), 0xFF);
    CHECK_INT(RM_CRC16_Get(buf, 0U), 0xFFFF);
}

static void case_crc_append_verify(void)
{
    uint8_t frame[64];

    fill_pattern(frame, sizeof(frame), 7U);

    /* CRC8 覆盖前 4 字节，写第 5 字节 */
    RM_CRC8_Append(frame, 5U);
    CHECK_INT(frame[4], ref_crc8(frame, 4U));
    CHECK_INT(RM_CRC8_Verify(frame), 1);

    /* CRC16 覆盖整帧除末 2 字节，低字节在前 */
    RM_CRC16_Append(frame, sizeof(frame));
    CHECK_INT(frame[sizeof(frame) - 2U], ref_crc16(frame, sizeof(frame) - 2U) & 0xFFU);
    CHECK_INT(frame[sizeof(frame) - 1U], (ref_crc16(frame, sizeof(frame) - 2U) >> 8) & 0xFFU);
    CHECK_INT(RM_CRC16_Verify(frame, sizeof(frame)), 1);

    /* 任意一字节被改都必须被发现：逐字节翻一位 */
    for (size_t i = 0U; i < sizeof(frame) - 2U; i++) {
        frame[i] ^= 0x01U;
        CHECK_INT(RM_CRC16_Verify(frame, sizeof(frame)), 0);
        frame[i] ^= 0x01U;
    }

    /* 参数防御 */
    CHECK_INT(RM_CRC8_Verify(NULL), 0);
    CHECK_INT(RM_CRC16_Verify(NULL, 16U), 0);
    CHECK_INT(RM_CRC16_Verify(frame, 2U), 0);
}

/*==============================================================================
 * 三、命令码表 vs 结构体尺寸
 *   命令码表、长度表、快照成员三者靠人工同步，这里用结构体 sizeof 做交叉验证，
 *   任何一处漏改都会被这个用例抓住。
 *============================================================================*/

typedef struct
{
    uint16_t cmd_id;
    uint16_t expect_len;
    const char *name;
} cmd_meta_t;

static const cmd_meta_t k_cmds[] = {
    { RM_CMD_GAME_STATUS,            (uint16_t)sizeof(RM_Game_Status_t),            "0x0001 game_status" },
    { RM_CMD_GAME_RESULT,            (uint16_t)sizeof(RM_Game_Result_t),            "0x0002 game_result" },
    { RM_CMD_GAME_ROBOT_HP,          (uint16_t)sizeof(RM_Game_Robot_HP_t),          "0x0003 robot_hp" },
    { RM_CMD_EVENT_DATA,             (uint16_t)sizeof(RM_Event_Data_t),             "0x0101 event_data" },
    { RM_CMD_REFEREE_WARNING,        (uint16_t)sizeof(RM_Referee_Warning_t),        "0x0104 warning" },
    { RM_CMD_DART_INFO,              (uint16_t)sizeof(RM_Dart_Info_t),              "0x0105 dart_info" },
    { RM_CMD_ROBOT_STATUS,           (uint16_t)sizeof(RM_Robot_Status_t),           "0x0201 robot_status" },
    { RM_CMD_POWER_HEAT_DATA,        (uint16_t)sizeof(RM_Power_Heat_Data_t),        "0x0202 power_heat" },
    { RM_CMD_ROBOT_POS,              (uint16_t)sizeof(RM_Robot_Pos_t),              "0x0203 robot_pos" },
    { RM_CMD_BUFF,                   (uint16_t)sizeof(RM_Buff_t),                   "0x0204 buff" },
    { RM_CMD_HURT_DATA,              (uint16_t)sizeof(RM_Hurt_Data_t),              "0x0206 hurt" },
    { RM_CMD_SHOOT_DATA,             (uint16_t)sizeof(RM_Shoot_Data_t),             "0x0207 shoot" },
    { RM_CMD_PROJECTILE_ALLOWANCE,   (uint16_t)sizeof(RM_Projectile_Allowance_t),   "0x0208 allowance" },
    { RM_CMD_RFID_STATUS,            (uint16_t)sizeof(RM_Rfid_Status_t),            "0x0209 rfid" },
    { RM_CMD_DART_CLIENT_CMD,        (uint16_t)sizeof(RM_Dart_Client_Cmd_t),        "0x020A dart_cmd" },
    { RM_CMD_GROUND_ROBOT_POSITION,  (uint16_t)sizeof(RM_Ground_Robot_Position_t),  "0x020B ground_pos" },
    { RM_CMD_RADAR_MARK_DATA,        (uint16_t)sizeof(RM_Radar_Mark_Data_t),        "0x020C mark" },
    { RM_CMD_SENTRY_INFO,            (uint16_t)sizeof(RM_Sentry_Info_t),            "0x020D sentry_info" },
    { RM_CMD_RADAR_INFO,             (uint16_t)sizeof(RM_Radar_Info_t),             "0x020E radar_info" },
    { RM_CMD_ROBOT_INTERACTION,      (uint16_t)sizeof(RM_Robot_Interaction_Data_t), "0x0301 interaction" },
    { RM_CMD_MAP_COMMAND,            (uint16_t)sizeof(RM_Map_Command_t),            "0x0303 map_cmd" },
    { RM_CMD_MAP_ROBOT_DATA,         (uint16_t)sizeof(RM_Map_Robot_Data_t),         "0x0305 map_robot" },
    { RM_CMD_MAP_DATA,               (uint16_t)sizeof(RM_Map_Data_t),               "0x0307 map_data" },
    { RM_CMD_CUSTOM_INFO,            (uint16_t)sizeof(RM_Custom_Info_t),            "0x0308 custom_info" },
    { RM_CMD_ROBOT_CUSTOM_DATA,      (uint16_t)sizeof(RM_Robot_Custom_Data_t),      "0x0310 robot_custom" },
    { RM_CMD_CUSTOM_CONTROL,         (uint16_t)sizeof(RM_Custom_Control_t),         "0x0311 custom_ctrl" },
    { RM_CMD_RADAR_ROBOT_POSITION,   (uint16_t)sizeof(RM_Radar_Robot_Position_t),   "0x0A01 radar_pos" },
    { RM_CMD_RADAR_ROBOT_HP,         (uint16_t)sizeof(RM_Radar_Robot_HP_t),         "0x0A02 radar_hp" },
    { RM_CMD_RADAR_ROBOT_PROJECTILE, (uint16_t)sizeof(RM_Radar_Robot_Projectile_t), "0x0A03 radar_proj" },
    { RM_CMD_RADAR_GLOBAL_INFO,      (uint16_t)sizeof(RM_Radar_Global_Info_t),      "0x0A04 radar_global" },
    { RM_CMD_RADAR_ROBOT_BUFF,       (uint16_t)sizeof(RM_Radar_Robot_Buff_t),       "0x0A05 radar_buff" },
    { RM_CMD_RADAR_KEY,              (uint16_t)sizeof(RM_Radar_Key_t),              "0x0A06 radar_key" },
};

#define CMD_COUNT (sizeof(k_cmds) / sizeof(k_cmds[0]))

/** @brief 快照成员指针表，顺序与 k_cmds 严格一致，用于逐字节比对解包结果 */
static void *ref_member(RM_Referee_t *ref, size_t i)
{
    static void *const dummy = 0;
    void *table[CMD_COUNT];
    size_t n = 0U;

    table[n++] = &ref->game_status;
    table[n++] = &ref->game_result;
    table[n++] = &ref->game_robot_hp;
    table[n++] = &ref->event_data;
    table[n++] = &ref->referee_warning;
    table[n++] = &ref->dart_info;
    table[n++] = &ref->robot_status;
    table[n++] = &ref->power_heat_data;
    table[n++] = &ref->robot_pos;
    table[n++] = &ref->buff;
    table[n++] = &ref->hurt_data;
    table[n++] = &ref->shoot_data;
    table[n++] = &ref->projectile_allowance;
    table[n++] = &ref->rfid_status;
    table[n++] = &ref->dart_client_cmd;
    table[n++] = &ref->ground_robot_position;
    table[n++] = &ref->radar_mark_data;
    table[n++] = &ref->sentry_info;
    table[n++] = &ref->radar_info;
    table[n++] = &ref->robot_interaction;
    table[n++] = &ref->map_command;
    table[n++] = &ref->map_robot_data;
    table[n++] = &ref->map_data;
    table[n++] = &ref->custom_info;
    table[n++] = &ref->robot_custom_data;
    table[n++] = &ref->custom_control;
    table[n++] = &ref->radar_robot_position;
    table[n++] = &ref->radar_robot_hp;
    table[n++] = &ref->radar_robot_projectile;
    table[n++] = &ref->radar_global_info;
    table[n++] = &ref->radar_robot_buff;
    table[n++] = &ref->radar_key;

    if (n != CMD_COUNT) {
        return (void *)dummy;   /* 表长度写错时直接空指针，用例会立刻炸出来 */
    }
    return table[i];
}

static void case_cmd_table_consistent(void)
{
    size_t i;

    CHECK_INT(RM_IDX_COUNT, CMD_COUNT);

    for (i = 0U; i < CMD_COUNT; i++) {
        CHECK_INT(RM_Cmd_Index_Of(k_cmds[i].cmd_id), i);
        CHECK_INT(RM_Cmd_Data_Len(k_cmds[i].cmd_id), k_cmds[i].expect_len);
    }

    /* 未知命令码 */
    CHECK_INT(RM_Cmd_Index_Of(0x0999U), RM_IDX_COUNT);
    CHECK_INT(RM_Cmd_Data_Len(0x0999U), 0);
}

/*==============================================================================
 * 四、组帧
 *============================================================================*/

static void case_pack_matches_reference_frame(void)
{
    uint8_t data[24];
    uint8_t got[64];
    uint8_t want[64];
    uint16_t n_got;
    uint16_t n_want;

    fill_pattern(data, sizeof(data), 3U);

    n_want = ref_build_frame(want, RM_CMD_ROBOT_POS, data, sizeof(data), 0x2AU);
    n_got  = RM_Frame_Pack(got, sizeof(got), RM_CMD_ROBOT_POS, data, sizeof(data), 0x2AU);

    CHECK_INT(n_got, n_want);
    CHECK_INT(n_got, sizeof(data) + 9U);
    CHECK_MEM(got, want, n_want);

    /* 关键字段单独点一下，读日志时不用数偏移 */
    CHECK_INT(got[0], 0xA5);
    CHECK_INT(s16le(&got[1]), sizeof(data));            /* data_length 小端 */
    CHECK_INT(got[3], 0x2AU);                           /* seq */
    CHECK_INT(s16le(&got[5]), RM_CMD_ROBOT_POS);        /* cmd_id 小端 */
    CHECK_INT(RM_CRC8_Verify(got), 1);
    CHECK_INT(RM_CRC16_Verify(got, n_got), 1);
}

static void case_pack_rejects_bad_args(void)
{
    uint8_t data[4] = { 1U, 2U, 3U, 4U };
    uint8_t out[RM_MAX_FRAME_LEN];
    uint8_t big[RM_MAX_DATA_LEN];

    memset(out, 0xEE, sizeof(out));
    memset(big, 0, sizeof(big));

    CHECK_INT(RM_Frame_Pack(NULL, sizeof(out), 0x0201U, data, 4U, 0U), 0);
    CHECK_INT(RM_Frame_Pack(out, sizeof(out), 0x0201U, data, RM_MAX_DATA_LEN + 1U, 0U), 0);
    CHECK_INT(RM_Frame_Pack(out, sizeof(out), 0x0201U, NULL, 4U, 0U), 0);
    CHECK_INT(RM_Frame_Pack(out, 12U, 0x0201U, data, 4U, 0U), 0);   /* 缓冲差 1 字节 */

    /* 参数非法时不允许动输出缓冲 */
    CHECK_INT(out[0], 0xEE);

    /* 边界：正好 300 字节可以，装得下就成功 */
    CHECK_INT(RM_Frame_Pack(out, sizeof(out), RM_CMD_ROBOT_CUSTOM_DATA, big,
                            RM_MAX_DATA_LEN, 0U),
              RM_MAX_FRAME_LEN);

    /* 空数据段也合法，长度 9 */
    CHECK_INT(RM_Frame_Pack(out, sizeof(out), RM_CMD_GAME_RESULT, NULL, 0U, 0U), 9);
}

/*==============================================================================
 * 五、解包：32 条命令逐一灌入，走真实 Parser 路径
 *============================================================================*/

#define STREAM_BUF 1024U

static uint8_t g_stream[STREAM_BUF];

static void case_roundtrip_all_cmds(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t data[RM_MAX_DATA_LEN];
    size_t  i;
    uint16_t len;
    uint16_t total;
    uint8_t  pass;

    RM_Referee_Ctx_Init(&ctx);

    /* 两轮不同内容，第二轮用来验证"整段覆盖"而不是"与旧数据混在一起" */
    for (pass = 0U; pass < 2U; pass++) {
        for (i = 0U; i < CMD_COUNT; i++) {
            len = k_cmds[i].expect_len;
            fill_pattern(data, len, (uint8_t)(i + pass));

            total = RM_Frame_Pack(g_stream, STREAM_BUF, k_cmds[i].cmd_id, data, len, 0U);
            CHECK_INT(total, len + 9U);

            CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 1000U + i), 1);
            CHECK_MEM(ref_member(&ctx.ref, i), data, len);
            CHECK_INT(ctx.ref.data_len[RM_Cmd_Index_Of(k_cmds[i].cmd_id)], len);
            CHECK_INT(ctx.ref.update_time[RM_Cmd_Index_Of(k_cmds[i].cmd_id)], 1000U + i);
            CHECK_INT(ctx.ref.frame_count[RM_Cmd_Index_Of(k_cmds[i].cmd_id)], pass + 1U);
        }
    }
}

static void case_decode_representative_fields(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[RM_MAX_DATA_LEN];
    uint16_t total;

    RM_Referee_Ctx_Init(&ctx);

    /* ---- 0x0203 三个 float：小端，且能表示负数与小数 ---- */
    {
        float xy[3] = { -1.25f, 3.5f, -179.75f };
        memcpy(data, xy, sizeof(xy));
        total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_ROBOT_POS, data, 12U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 500U), 1);
        CHECK_NEAR(ctx.ref.robot_pos.x, -1.25, 1e-6);
        CHECK_NEAR(ctx.ref.robot_pos.y, 3.5, 1e-6);
        CHECK_NEAR(ctx.ref.robot_pos.angle, -179.75, 1e-6);
    }

    /* ---- 0x0001 4bit + 4bit + u16 + u64：位域与 64 位字段都不许错位 ---- */
    {
        uint64_t stamp = 0x1122334455667788ULL;
        memset(data, 0, sizeof(data));
        data[0] = (uint8_t)((4U << 4) | 3U);   /* game_progress=4, game_type=3 */
        data[1] = 0x2CU;                        /* stage_remain_time 低字节 = 44 */
        data[2] = 0x01U;
        memcpy(&data[3], &stamp, sizeof(stamp));
        total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_GAME_STATUS, data, 11U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 600U), 1);
        CHECK_INT(ctx.ref.game_status.game_type, 3);
        CHECK_INT(ctx.ref.game_status.game_progress, 4);
        CHECK_INT(ctx.ref.game_status.stage_remain_time, 300);
        CHECK_INT(ctx.ref.game_status.sync_time_stamp >> 56, 0x11);
    }

    /* ---- 0x0201 三个位标志挤在最后一字节 ---- */
    {
        memset(data, 0, 17U);
        data[0] = 7U;                            /* robot_id */
        data[16] = 0x05U;                        /* gimbal=1, chassis=0, shooter=1 */
        total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_ROBOT_STATUS, data, 17U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 700U), 1);
        CHECK_INT(ctx.ref.robot_status.robot_id, 7);
        CHECK_INT(ctx.ref.robot_status.power_management_gimbal_output, 1);
        CHECK_INT(ctx.ref.robot_status.power_management_chassis_output, 0);
        CHECK_INT(ctx.ref.robot_status.power_management_shooter_output, 1);
    }

    /* ---- 0x0A05 深处字段（偏移 35 / 41）：验证长度表没写串 ---- */
    {
        memset(data, 0, 47U);
        data[35] = 3U;                           /* sentry_posture 进攻 */
        data[36] = 1U;                           /* heavy_status 战亡 */
        data[41] = 0x34U;                        /* fortify_center_x = 0x1234 */
        data[42] = 0x12U;
        total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_RADAR_ROBOT_BUFF, data, 47U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 800U), 1);
        CHECK_INT(ctx.ref.radar_robot_buff.sentry_posture, 3);
        CHECK_INT(ctx.ref.radar_robot_buff.heavy_status, 1);
        CHECK_INT(ctx.ref.radar_robot_buff.fortify_center_x, 0x1234);
    }

    /* ---- 0x0206 bitfield 前 4 位 + 后 4 位 ---- */
    {
        memset(data, 0, 7U);
        data[0] = (uint8_t)((5U << 4) | 2U);     /* 装甲 2，原因 5 */
        total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_HURT_DATA, data, 7U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 900U), 1);
        CHECK_INT(ctx.ref.hurt_data.armor_id, 2);
        CHECK_INT(ctx.ref.hurt_data.HP_deduction_reason, 5);
    }
}

/*==============================================================================
 * 六、串口真实场景：分片 / 连帧 / 噪声 / 坏帧
 *============================================================================*/

static void case_stream_fragmented(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[24];
    uint8_t  frame[64];
    float    want;
    uint16_t total;
    uint16_t i;
    uint16_t got = 0U;
    uint8_t  frames_this_push;

    RM_Referee_Ctx_Init(&ctx);
    fill_pattern(data, sizeof(data), 9U);
    total = ref_build_frame(frame, RM_CMD_ROBOT_POS, data, sizeof(data), 3U);
    memcpy(&want, &data[0], sizeof(want));

    /* 一字节一字节地喂：典型的"半帧就断"场景，残帧必须被保住 */
    for (i = 0U; i < total; i++) {
        frames_this_push = RM_Referee_Ctx_Push(&ctx, &frame[i], 1U, 100U + i);

        if (i + 1U < total) {
            CHECK_INT(frames_this_push, 0);      /* 还没齐，不许提前出帧 */
        } else {
            CHECK_INT(frames_this_push, 1);
        }
        got = (uint16_t)(got + frames_this_push);
    }

    CHECK_INT(got, 1);
    CHECK_NEAR(ctx.ref.robot_pos.x, want, 1e-6);
    CHECK_INT(ctx.parser.len, 0);                /* 缓冲已清空 */
}

static void case_stream_multi_frame_single_push(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[24];
    uint16_t pos = 0U;
    uint16_t n;

    RM_Referee_Ctx_Init(&ctx);

    /* 三帧拼成一次 DMA 事件：真实串口一次读回好几帧非常常见 */
    fill_pattern(data, sizeof(data), 1U);
    pos = (uint16_t)(pos + ref_build_frame(&g_stream[pos], RM_CMD_ROBOT_POS, data, 12U, 0U));
    fill_pattern(data, sizeof(data), 2U);
    pos = (uint16_t)(pos + ref_build_frame(&g_stream[pos], RM_CMD_POWER_HEAT_DATA, data, 14U, 1U));
    fill_pattern(data, sizeof(data), 3U);
    pos = (uint16_t)(pos + ref_build_frame(&g_stream[pos], RM_CMD_RADAR_KEY, data, 6U, 2U));

    n = RM_Referee_Ctx_Push(&ctx, g_stream, pos, 2000U);
    CHECK_INT(n, 3);
    CHECK_INT(ctx.parser.frame_ok_cnt, 3);
    CHECK_MEM(&ctx.ref.radar_key, data, 6U);
}

static void case_stream_leading_noise(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[12];
    uint16_t pos = 0U;
    uint16_t n;
    float    xy[3] = { 1.5f, -2.5f, 90.0f };

    RM_Referee_Ctx_Init(&ctx);

    /* 噪声里故意混进 0xA5（假帧头）和 0xA9（别的链路帧头） */
    g_stream[pos++] = 0x00U;
    g_stream[pos++] = 0xA5U;
    g_stream[pos++] = 0xFFU;
    g_stream[pos++] = 0xFFU;
    g_stream[pos++] = 0xA9U;
    g_stream[pos++] = 0x53U;
    g_stream[pos++] = 0xA5U;
    g_stream[pos++] = 0x00U;

    memset(data, 0, sizeof(data));
    memcpy(data, xy, sizeof(xy));
    pos = (uint16_t)(pos + ref_build_frame(&g_stream[pos], RM_CMD_ROBOT_POS, data, 12U, 0U));

    n = RM_Referee_Ctx_Push(&ctx, g_stream, pos, 2100U);
    CHECK_INT(n, 1);
    CHECK_NEAR(ctx.ref.robot_pos.x, 1.5, 1e-6);
    CHECK_NEAR(ctx.ref.robot_pos.angle, 90.0, 1e-6);
    CHECK_INT(ctx.parser.crc_err_cnt > 0U, 1);   /* 假帧头确实被 CRC8 挡过 */
}

static void case_stream_payload_with_sof(void)
{
    static RM_Referee_Ctx_t ctx;
    static uint8_t payload[RM_MAX_DATA_LEN];
    uint8_t  tail[12];
    uint16_t pos = 0U;
    uint16_t n;
    uint16_t i;
    float    xy[3] = { 7.0f, 8.0f, 9.0f };

    RM_Referee_Ctx_Init(&ctx);

    /* 0x0310 的数据段全部填 0xA5：如果解析器"扫到帧头就解"，必错位 */
    memset(payload, 0xA5, sizeof(payload));
    pos = ref_build_frame(g_stream, RM_CMD_ROBOT_CUSTOM_DATA, payload,
                          RM_MAX_DATA_LEN, 0U);
    CHECK_INT(pos, RM_MAX_FRAME_LEN);

    /* 紧跟一帧正常数据，验证没有被前面 309 字节带偏 */
    memset(tail, 0, sizeof(tail));
    memcpy(tail, xy, sizeof(xy));
    pos = (uint16_t)(pos + ref_build_frame(&g_stream[pos], RM_CMD_ROBOT_POS, tail, 12U, 0U));

    n = RM_Referee_Ctx_Push(&ctx, g_stream, pos, 2200U);
    CHECK_INT(n, 2);
    for (i = 0U; i < 300U; i++) {
        if (ctx.ref.robot_custom_data.data[i] != 0xA5U) {
            CHECK_INT(ctx.ref.robot_custom_data.data[i], 0xA5);   /* 只报第一处 */
            break;
        }
    }
    CHECK_NEAR(ctx.ref.robot_pos.x, 7.0, 1e-6);
    CHECK_NEAR(ctx.ref.robot_pos.angle, 9.0, 1e-6);
}

static void case_stream_bad_crc_rejected(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[12];
    uint16_t total;
    float    xy[3] = { 1.0f, 2.0f, 3.0f };

    RM_Referee_Ctx_Init(&ctx);
    memset(data, 0, sizeof(data));
    memcpy(data, xy, sizeof(xy));

    /* 先收一帧好的，建立基线 */
    total = ref_build_frame(g_stream, RM_CMD_ROBOT_POS, data, 12U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 3000U), 1);

    /* 同一帧改坏一个数据字节：必须整帧丢弃，旧值保持不变 */
    xy[0] = 99.0f;
    memcpy(data, xy, sizeof(xy));
    total = ref_build_frame(g_stream, RM_CMD_ROBOT_POS, data, 12U, 0U);
    g_stream[9] ^= 0x40U;

    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 3100U), 0);
    CHECK_NEAR(ctx.ref.robot_pos.x, 1.0, 1e-6);
    CHECK_INT(ctx.ref.update_time[RM_IDX_ROBOT_POS], 3000U);
    CHECK_INT(ctx.parser.crc_err_cnt > 0U, 1);
}

static void case_stream_oversize_and_overflow(void)
{
    static RM_Referee_Ctx_t ctx;
    static uint8_t huge[RM_PARSER_BUF_SIZE + 64U];
    static uint8_t payload[RM_MAX_DATA_LEN];
    uint16_t total;
    unsigned before;

    RM_Referee_Ctx_Init(&ctx);
    memset(huge, 0x33, sizeof(huge));

    /* 1) 单次长度超过解析器缓冲区：直接丢弃并记账，不许越界写 */
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, huge, (uint16_t)sizeof(huge), 4000U), 0);
    CHECK_INT(ctx.parser.len, 0);
    CHECK_INT(ctx.parser.drop_cnt, sizeof(huge));

    /* 2) 残帧 + 本次数据超容量：丢掉残帧重新同步，之后仍能正常收帧。
       造一个"一帧只来了 304 字节、链路又突然灌进一大坨"的场面：
       304 + 250 > 512，只能丢残帧，否则缓冲会被永久卡死。 */
    memset(payload, 0, sizeof(payload));
    total = ref_build_frame(g_stream, RM_CMD_ROBOT_CUSTOM_DATA, payload, RM_MAX_DATA_LEN, 0U);
    (void)RM_Referee_Ctx_Push(&ctx, g_stream, (uint16_t)(total - 5U), 4100U);
    CHECK_INT(ctx.parser.len, total - 5U);                  /* 半帧留在缓冲区里等 */
    CHECK_INT(ctx.parser.frame_ok_cnt, 0);

    before = ctx.parser.drop_cnt;
    (void)RM_Referee_Ctx_Push(&ctx, huge, 250U, 4200U);
    CHECK_INT(ctx.parser.drop_cnt > before, 1);             /* 残帧被丢弃并记账 */
    CHECK_INT(ctx.parser.len <= RM_PARSER_BUF_SIZE, 1);

    {
        uint8_t data[6] = { 'A', 'B', 'C', '1', '2', '3' };
        total = ref_build_frame(g_stream, RM_CMD_RADAR_KEY, data, 6U, 0U);
        CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 5000U), 1);
        CHECK_MEM(&ctx.ref.radar_key, data, 6U);
    }
}

static void case_unknown_cmd_is_skipped(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };
    uint16_t total;

    RM_Referee_Ctx_Init(&ctx);

    /* 协议没定义的命令码：帧本身合法，解析器要认，快照不更新 */
    total = ref_build_frame(g_stream, 0x0999U, data, 8U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 6000U), 0);
    CHECK_INT(ctx.parser.frame_ok_cnt, 1);

    /* 紧跟一帧真实命令，不能受前一条影响 */
    total = ref_build_frame(g_stream, RM_CMD_RADAR_KEY, data, 6U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 6100U), 1);
}

static void case_short_data_len_rejected(void)
{
    static RM_Referee_t ref;
    uint8_t data[32];

    RM_Referee_Init(&ref);
    fill_pattern(data, sizeof(data), 5U);

    /* 协议长度 24 的命令只给 23 字节：必须拒绝，且不许动快照 */
    CHECK_INT(RM_Referee_Update(&ref, RM_CMD_GAME_ROBOT_HP, data, 23U, 100U), 0);
    CHECK_INT(ref.update_time[RM_IDX_GAME_ROBOT_HP], 0);
    CHECK_MEM(&ref.game_robot_hp, (const uint8_t[24]){ 0 }, 24U);

    /* 多给一些是允许的（协议升版可能出现更长的数据段） */
    CHECK_INT(RM_Referee_Update(&ref, RM_CMD_GAME_ROBOT_HP, data, 26U, 200U), 1);
    CHECK_MEM(&ref.game_robot_hp, data, 24U);
    CHECK_INT(ref.data_len[RM_IDX_GAME_ROBOT_HP], 26);
}

/*==============================================================================
 * 七、变长命令：0x0301 / 0x0310 / 0x0311
 *============================================================================*/

static void case_variable_length_cmds(void)
{
    static RM_Referee_Ctx_t ctx;
    uint8_t  data[RM_MAX_DATA_LEN];
    uint16_t total;

    RM_Referee_Ctx_Init(&ctx);

    /* ---- 0x0301 先长后短：短帧必须把尾部残留清 0，不能读到上一帧内容 ---- */
    memset(data, 0xAB, sizeof(data));
    data[0] = 0x01U;                             /* data_cmd_id = 0x0101 */
    data[1] = 0x01U;
    data[2] = 0x05U;                             /* sender_id */
    total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_ROBOT_INTERACTION, data, 100U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 7000U), 1);
    CHECK_INT(ctx.ref.robot_interaction.data_cmd_id, 0x0101);
    CHECK_INT(ctx.ref.robot_interaction.user_data[93], 0xAB);   /* 6 + 93 = 99 */

    memset(data, 0xCD, sizeof(data));
    total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_ROBOT_INTERACTION, data, 10U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 7100U), 1);
    CHECK_INT(ctx.ref.robot_interaction.user_data[0], 0xCD);
    CHECK_INT(ctx.ref.robot_interaction.user_data[3], 0xCD);    /* 最后一个有效字节 */
    CHECK_INT(ctx.ref.robot_interaction.user_data[4], 0x00);    /* 之后必须清零 */
    CHECK_INT(ctx.ref.robot_interaction.user_data[100], 0x00);

    /* 0x0301 连 6 字节头都不够：拒绝 */
    total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_ROBOT_INTERACTION, data, 5U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 7200U), 0);

    /* ---- 0x0311 只来 20 字节：接受，其余补 0，长度如实记录 ---- */
    fill_pattern(data, 20U, 4U);
    total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_CUSTOM_CONTROL, data, 20U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 7300U), 1);
    CHECK_MEM(&ctx.ref.custom_control.data[0], data, 20U);
    CHECK_INT(ctx.ref.custom_control.data[20], 0);
    CHECK_INT(ctx.ref.data_len[RM_IDX_CUSTOM_CONTROL], 20);

    /* 0 字节数据段的 0x0311：拒绝 */
    total = RM_Frame_Pack(g_stream, STREAM_BUF, RM_CMD_CUSTOM_CONTROL, NULL, 0U, 0U);
    CHECK_INT(RM_Referee_Ctx_Push(&ctx, g_stream, total, 7400U), 0);
}

/*==============================================================================
 * 八、数据新鲜度
 *============================================================================*/

static void case_freshness(void)
{
    static RM_Referee_t ref;
    uint8_t data[12];

    RM_Referee_Init(&ref);
    memset(data, 0, sizeof(data));

    /* 从没收到过 */
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 100U, 300U), 0);

    CHECK_INT(RM_Referee_Update(&ref, RM_CMD_ROBOT_POS, data, 12U, 1000U), 1);
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 1000U, 300U), 1);
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 1300U, 300U), 1);  /* 刚好等于门限算新鲜 */
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 1301U, 300U), 0);
    /* 时间戳回退（now 早于 update_time）：按"不可信"处理，不当成新鲜数据，
       否则一次时间基准跳变就会让所有断联保护沉默 */
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 999U, 300U), 0);

    /* 32 位毫秒计数回绕：time=0xFFFFFFF0，now=0x10，差值 32ms */
    CHECK_INT(RM_Referee_Update(&ref, RM_CMD_ROBOT_POS, data, 12U, 0xFFFFFFF0U), 1);
    CHECK_INT(RM_Referee_Is_Fresh(&ref, RM_CMD_ROBOT_POS, 0x00000010U, 300U), 1);

    /* 未知命令码、空指针 */
    CHECK_INT(RM_Referee_Is_Fresh(&ref, 0x0999U, 1000U, 300U), 0);
    CHECK_INT(RM_Referee_Is_Fresh(NULL, RM_CMD_ROBOT_POS, 1000U, 300U), 0);
}

/*==============================================================================
 * 九、位域结构体布局（0x0301 绘图子命令）
 *   位域在不同编译器上的排布是实现相关的，头文件注释里承诺了具体位置，
 *   这里按协议字节图自己拼一段内存再 memcpy 进去，验证承诺兑现。
 *============================================================================*/

static void case_figure_bitfield_layout(void)
{
    uint8_t raw[15];
    RM_Interaction_Figure_t fig;
    uint32_t w0;
    uint32_t w1;
    uint32_t w2;

    memset(raw, 0, sizeof(raw));
    raw[0] = 'A';
    raw[1] = 'B';
    raw[2] = 'C';

    /* 第 1 个 32 位字（偏移 3） */
    w0 = (uint32_t)(1U)            /* operate_type  bit0-2  = 1 增加 */
       | (uint32_t)(6U << 3)       /* figure_type   bit3-5  = 6 整型数 */
       | (uint32_t)(5U << 6)       /* layer         bit6-9  = 5 */
       | (uint32_t)(8U << 10)      /* color         bit10-13= 8 白 */
       | (uint32_t)(0x15U << 14)   /* details_a     bit14-22 */
       | (uint32_t)(0x1A5U << 23); /* details_b     bit23-31 */

    /* 第 2 个 32 位字（偏移 7） */
    w1 = (uint32_t)(12U)           /* width          bit0-9  */
       | (uint32_t)(800U << 10)    /* start_x        bit10-20 */
       | (uint32_t)(600U << 21);   /* start_y        bit21-31 */

    /* 第 3 个 32 位字（偏移 11） */
    w2 = (uint32_t)(100U)          /* details_c      bit0-9  */
       | (uint32_t)(200U << 10)    /* details_d      bit10-20 */
       | (uint32_t)(300U << 21);   /* details_e      bit21-31 */

    memcpy(&raw[3], &w0, 4U);
    memcpy(&raw[7], &w1, 4U);
    memcpy(&raw[11], &w2, 4U);

    memcpy(&fig, raw, sizeof(raw));

    CHECK_INT(fig.figure_name[0], 'A');
    CHECK_INT(fig.figure_name[2], 'C');
    CHECK_INT(fig.operate_type, 1);
    CHECK_INT(fig.figure_type, 6);
    CHECK_INT(fig.layer, 5);
    CHECK_INT(fig.color, 8);
    CHECK_INT(fig.details_a, 0x15);
    CHECK_INT(fig.details_b, 0x1A5);
    CHECK_INT(fig.width, 12);
    CHECK_INT(fig.start_x, 800);
    CHECK_INT(fig.start_y, 600);
    CHECK_INT(fig.details_c, 100);
    CHECK_INT(fig.details_d, 200);
    CHECK_INT(fig.details_e, 300);
}

static void case_bit_helpers(void)
{
    uint32_t v = 0xDEADBEEFU;

    CHECK_INT(RM_Bits_Get(v, 0U, 4U), 0xF);
    CHECK_INT(RM_Bits_Get(v, 28U, 4U), 0xD);
    CHECK_INT(RM_Bits_Get(v, 8U, 8U), 0xBE);
    CHECK_INT(RM_Bits_Get(v, 0U, 32U), 0xDEADBEEF);
    CHECK_INT(RM_Bits_Get(v, 0U, 0U), 0);          /* 宽度 0 返回 0，不许未定义移位 */
    CHECK_INT(RM_Bits_Get(v, 32U, 4U), 0);
    CHECK_INT(RM_Bits_Get(v, 24U, 16U), 0xDE);

    CHECK_INT(RM_Bits_Get64(0x1122334455667788ULL, 56U, 8U), 0x11);
    CHECK_INT(RM_Bits_Get64(0x1122334455667788ULL, 0U, 64U), 0x1122334455667788ULL >> 0);
}

/*==============================================================================
 * 十、随机字节流：宁可多跑一遍，也不能在为噪声分配内存时挂掉
 *============================================================================*/

static void case_fuzz_noise_stream(void)
{
    static RM_Referee_Ctx_t ctx;
    static uint8_t stream[STREAM_BUF];
    uint8_t  data[24];
    uint16_t valid_len;
    uint16_t pos;
    uint16_t fed;
    uint16_t chunk;
    unsigned round;
    unsigned injected = 0U;
    unsigned seen     = 0U;

    test_rand_reset(0x5EED1234U);
    RM_Referee_Ctx_Init(&ctx);

    for (round = 0U; round < 200U; round++) {
        /* 一段随机噪声 + 一帧真帧，整体再用随机分片喂进去 */
        fill_pattern(data, 12U, (uint8_t)round);
        valid_len = ref_build_frame(g_stream, RM_CMD_ROBOT_POS, data, 12U, 0U);

        pos = (uint16_t)test_rand_range(0U, 48U);
        for (uint16_t i = 0U; i < pos; i++) {
            stream[i] = (uint8_t)test_rand_next();
        }
        memcpy(&stream[pos], g_stream, valid_len);
        pos = (uint16_t)(pos + valid_len);
        injected++;

        for (fed = 0U; fed < pos; ) {
            chunk = (uint16_t)test_rand_range(1U, 13U);
            if ((uint32_t)fed + chunk > (uint32_t)pos) {
                chunk = (uint16_t)(pos - fed);
            }
            seen += RM_Referee_Ctx_Push(&ctx, &stream[fed], chunk, 10000U + round);
            fed = (uint16_t)(fed + chunk);
        }
    }

    /* 噪声再多，插进去的真帧一帧都不许丢 */
    CHECK(seen >= injected);
    CHECK(ctx.parser.len <= RM_PARSER_BUF_SIZE);
    CHECK_INT(ctx.parser.frame_ok_cnt >= injected, 1);
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("referee protocol (串口协议 + 流式解析)");

    TEST_CASE("crc 与逐位参考实现一致")            { case_crc_matches_reference(); }
    TEST_CASE("crc append/verify 与篡改检测")       { case_crc_append_verify(); }
    TEST_CASE("命令码表与结构体尺寸一致")            { case_cmd_table_consistent(); }
    TEST_CASE("组帧与参考组帧逐字节一致")            { case_pack_matches_reference_frame(); }
    TEST_CASE("组帧参数防御")                        { case_pack_rejects_bad_args(); }
    TEST_CASE("32 条命令全量解包并覆盖旧数据")        { case_roundtrip_all_cmds(); }
    TEST_CASE("代表性字段解码（位域/浮点/深偏移）")   { case_decode_representative_fields(); }
    TEST_CASE("一字节一字节分片喂入")                { case_stream_fragmented(); }
    TEST_CASE("一次喂入多帧")                        { case_stream_multi_frame_single_push(); }
    TEST_CASE("前导噪声与假帧头")                    { case_stream_leading_noise(); }
    TEST_CASE("数据段含 0xA5 不错位")                { case_stream_payload_with_sof(); }
    TEST_CASE("坏 CRC 整帧丢弃")                     { case_stream_bad_crc_rejected(); }
    TEST_CASE("超长输入与缓冲区溢出恢复")            { case_stream_oversize_and_overflow(); }
    TEST_CASE("未知命令码识别但不更新快照")          { case_unknown_cmd_is_skipped(); }
    TEST_CASE("数据段过短被拒绝")                    { case_short_data_len_rejected(); }
    TEST_CASE("变长命令 0x0301/0x0311")              { case_variable_length_cmds(); }
    TEST_CASE("数据新鲜度与毫秒回绕")                { case_freshness(); }
    TEST_CASE("0x0301 图形位域布局")                 { case_figure_bitfield_layout(); }
    TEST_CASE("位域取值工具")                        { case_bit_helpers(); }
    TEST_CASE("随机噪声流中不丢真帧")                { case_fuzz_noise_stream(); }

    return TEST_DONE();
}

