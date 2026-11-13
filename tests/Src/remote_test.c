/**
 ******************************************************************************
 * @file    remote_test.c
 * @brief   遥控链路（DBUS / 图传 VT13 / 图传 0x0311）在环测试
 ******************************************************************************
 * @note    这条链路是"人肉输入"的唯一入口，出错的表现是云台抽一下、按了没反应、
 *          或者更糟——遥控器早就断了但代码以为还在线。
 *
 *          所以这里的重点不是"字段能不能解出来"，而是：
 *            1) 位域顺序对不对（11 bit 通道挤在 5 个字节里，错一位全错）；
 *            2) 键位表是不是 16 个全对（不能只测 W）；
 *            3) 混流时会不会错位（0x0310 的 300 字节里完全可能出现 A9 53 帧头，
 *               如果实现"扫到帧头就解"就会把一帧切成两半，后面全错）；
 *            4) 断联判据是否可信（返回值必须是"本次解出的完整遥控帧数"）。
 *
 *          组帧一律用本文件里的编码器，按协议字节图独立实现，
 *          不复用被测代码的任何解码逻辑。
 ******************************************************************************
 */
#include <stdint.h>
#include <string.h>

#include "crc_check.h"
#include "remote_data.h"
#include "test.h"

#define PI_F 3.14159265358979f

/*==============================================================================
 * 一、组帧工具（独立于被测代码）
 *============================================================================*/

/** @brief DBUS 18 字节帧（无帧头无 CRC，只有长度） */
static void dr16_encode(uint8_t f[DR16_RX_LEN],
                        uint16_t ch0, uint16_t ch1, uint16_t ch2, uint16_t ch3,
                        uint8_t s1, uint8_t s2,
                        int16_t mouse_x, int16_t mouse_y, int16_t mouse_z,
                        uint8_t press_l, uint8_t press_r, uint16_t keys)
{
    uint16_t mx = (uint16_t)mouse_x;
    uint16_t my = (uint16_t)mouse_y;
    uint16_t mz = (uint16_t)mouse_z;

    memset(f, 0, DR16_RX_LEN);

    f[0] = (uint8_t)(ch0 & 0xFFU);
    f[1] = (uint8_t)((ch0 >> 8) | ((ch1 & 0x1FU) << 3));
    f[2] = (uint8_t)((ch1 >> 5) | ((ch2 & 0x03U) << 6));
    f[3] = (uint8_t)(ch2 >> 2);
    f[4] = (uint8_t)((ch2 >> 10) | ((ch3 & 0x7FU) << 1));
    /* bit4-5 = s2，bit6-7 = s1 */
    f[5] = (uint8_t)((ch3 >> 7) | ((s2 & 0x03U) << 4) | ((s1 & 0x03U) << 6));

    f[6]  = (uint8_t)mx;
    f[7]  = (uint8_t)(mx >> 8);
    f[8]  = (uint8_t)my;
    f[9]  = (uint8_t)(my >> 8);
    f[10] = (uint8_t)mz;
    f[11] = (uint8_t)(mz >> 8);
    f[12] = press_l;
    f[13] = press_r;
    f[14] = (uint8_t)keys;
    f[15] = (uint8_t)(keys >> 8);
}

/** @brief 图传 VT13 遥控帧：A9 53 + 17 字节载荷 + CRC16，共 21 字节 */
static void vt13_encode(uint8_t f[VT13_RX_LEN],
                        uint16_t ch0, uint16_t ch1, uint16_t ch2, uint16_t ch3,
                        uint8_t toggle, uint8_t pause, uint8_t left_btn,
                        uint8_t right_btn, uint16_t dial, uint8_t trigger,
                        int16_t mouse_x, int16_t mouse_y, int16_t mouse_z,
                        uint8_t mouse_flags, uint16_t keys)
{
    uint8_t *p = &f[2];
    uint16_t mx = (uint16_t)mouse_x;
    uint16_t my = (uint16_t)mouse_y;
    uint16_t mz = (uint16_t)mouse_z;

    memset(f, 0, VT13_RX_LEN);
    f[0] = 0xA9U;
    f[1] = 0x53U;

    p[0] = (uint8_t)(ch0 & 0xFFU);
    p[1] = (uint8_t)((ch0 >> 8) | ((ch1 & 0x1FU) << 3));
    p[2] = (uint8_t)((ch1 >> 5) | ((ch2 & 0x03U) << 6));
    p[3] = (uint8_t)(ch2 >> 2);
    p[4] = (uint8_t)((ch2 >> 10) | ((ch3 & 0x7FU) << 1));
    p[5] = (uint8_t)((ch3 >> 7) | ((toggle & 0x03U) << 4) |
                     ((pause & 0x01U) << 6) | ((left_btn & 0x01U) << 7));
    p[6] = (uint8_t)((right_btn & 0x01U) | ((dial & 0x7FU) << 1));
    p[7] = (uint8_t)(((dial >> 7) & 0x0FU) | ((trigger & 0x01U) << 4));
    p[8]  = (uint8_t)mx;
    p[9]  = (uint8_t)(mx >> 8);
    p[10] = (uint8_t)my;
    p[11] = (uint8_t)(my >> 8);
    p[12] = (uint8_t)mz;
    p[13] = (uint8_t)(mz >> 8);
    p[14] = mouse_flags;
    p[15] = (uint8_t)keys;
    p[16] = (uint8_t)(keys >> 8);

    Append_CRC16_Check_Sum(f, VT13_RX_LEN);
}

/** @brief 图传 0x0311 帧：A5 + 长度 + seq + CRC8 + cmd + 数据 + CRC16 */
static uint16_t image_link_encode(uint8_t *out, uint16_t cmd_id,
                                 const uint8_t *payload, uint16_t payload_len,
                                 uint16_t declared_len)
{
    uint16_t total = (uint16_t)(declared_len + LEN_HEADER + LEN_CMDID + LEN_TAIL);
    uint16_t copy_len = (payload_len < declared_len) ? payload_len : declared_len;

    memset(out, 0, total);
    out[0] = 0xA5U;
    out[1] = (uint8_t)(declared_len & 0xFFU);
    out[2] = (uint8_t)(declared_len >> 8);
    out[3] = 0x01U;
    /* out[4] 由 CRC8 填 */
    out[5] = (uint8_t)(cmd_id & 0xFFU);
    out[6] = (uint8_t)(cmd_id >> 8);
    memcpy(&out[LEN_HEADER + LEN_CMDID], payload, copy_len);

    Append_CRC8_Check_Sum(out, LEN_HEADER);
    Append_CRC16_Check_Sum(out, total);
    return total;
}

static void vt13_payload_from_floats(uint8_t *payload, uint16_t len,
                                     const float *angles, unsigned count)
{
    memset(payload, 0, len);
    for (unsigned i = 0U; i < count; i++) {
        memcpy(&payload[i * 4U], &angles[i], sizeof(float));
    }
}

/*==============================================================================
 * 二、DR16（旧遥控器）
 *============================================================================*/

static void case_dr16_channels_and_deadband(void)
{
    Remote_Pack_t pack;
    uint8_t f[DR16_RX_LEN];

    memset(&pack, 0, sizeof(pack));
    dr16_encode(f, 1684U, 364U, 1300U, 1026U, 3U, 2U,
                -123, 456, -789, 1U, 1U, 0x5AA5U);
    DR16_Conversion(f, &pack);

    CHECK_INT(pack.rc.ch0, 1684);
    CHECK_INT(pack.rc.ch1, 364);
    CHECK_INT(pack.rc.ch2, 1300);
    CHECK_INT(pack.rc.ch3, 1024);        /* 1026 落在死区内，被吸到中位 */
    CHECK_INT(pack.rc.s1, 3);
    CHECK_INT(pack.rc.s2, 2);

    CHECK_NEAR(pack.rc.std_ch0, 1.0, 1e-6);
    CHECK_NEAR(pack.rc.std_ch1, -1.0, 1e-6);
    CHECK_NEAR(pack.rc.std_ch3, 0.0, 1e-6);

    CHECK_INT(pack.mouse.x, -123);
    CHECK_INT(pack.mouse.y, 456);
    CHECK_INT(pack.mouse.z, -789);
    CHECK_INT(pack.mouse.press_l, 1);
    CHECK_INT(pack.mouse.press_r, 1);
    CHECK_INT(pack.mouse.press_mid, 0);  /* DBUS 没有中键 */

    CHECK_INT(pack.key.v, 0x5AA5);
    CHECK_INT(pack.crc_16, 0);           /* DBUS 不带 CRC */
}

static void case_dr16_deadband_edges(void)
{
    Remote_Pack_t pack;
    uint8_t f[DR16_RX_LEN];

    /* 死区 ±4 内吸到中位，±5 原样保留：两条边都要测，否则死区宽度写错了也不知道 */
    memset(&pack, 0, sizeof(pack));
    dr16_encode(f, 1028U, 1020U, 1029U, 1019U, 1U, 1U, 0, 0, 0, 0U, 0U, 0U);
    DR16_Conversion(f, &pack);
    CHECK_INT(pack.rc.ch0, 1024);
    CHECK_INT(pack.rc.ch1, 1024);
    CHECK_INT(pack.rc.ch2, 1029);
    CHECK_INT(pack.rc.ch3, 1019);
}

static void case_dr16_key_bitmap_to_flags(void)
{
    static const struct
    {
        uint16_t bit;
        const char *name;
    } k_keys[] = {
        { KEY_PRESSED_OFFSET_W,     "W"     },
        { KEY_PRESSED_OFFSET_S,     "S"     },
        { KEY_PRESSED_OFFSET_A,     "A"     },
        { KEY_PRESSED_OFFSET_D,     "D"     },
        { KEY_PRESSED_OFFSET_SHIFT, "SHIFT" },
        { KEY_PRESSED_OFFSET_CTRL,  "CTRL"  },
        { KEY_PRESSED_OFFSET_Q,     "Q"     },
        { KEY_PRESSED_OFFSET_E,     "E"     },
        { KEY_PRESSED_OFFSET_R,     "R"     },
        { KEY_PRESSED_OFFSET_F,     "F"     },
        { KEY_PRESSED_OFFSET_G,     "G"     },
        { KEY_PRESSED_OFFSET_Z,     "Z"     },
        { KEY_PRESSED_OFFSET_X,     "X"     },
        { KEY_PRESSED_OFFSET_C,     "C"     },
        { KEY_PRESSED_OFFSET_V,     "V"     },
        { KEY_PRESSED_OFFSET_B,     "B"     },
    };

    /* 位图 -> 单键标志：16 个键逐一验证，防止摊子写漏一个或者位号错位 */
    for (unsigned i = 0U; i < sizeof(k_keys) / sizeof(k_keys[0]); i++) {
        Remote_Pack_t pack;
        uint8_t f[DR16_RX_LEN];
        const uint8_t *flags = &pack.key.press_w;   /* press_w..press_b 连续排列 */

        memset(&pack, 0, sizeof(pack));
        dr16_encode(f, 1024U, 1024U, 1024U, 1024U, 1U, 1U, 0, 0, 0, 0U, 0U, k_keys[i].bit);
        DR16_Conversion(f, &pack);

        for (unsigned k = 0U; k < 16U; k++) {
            CHECK_INT(flags[k], (k == i) ? 1 : 0);
        }
    }
}

static void case_dr16_clears_new_remote_fields(void)
{
    Remote_Pack_t pack;
    uint8_t f_dr16[DR16_RX_LEN];
    uint8_t f_vt13[VT13_RX_LEN];
    VT13_Rx_Struct internal;

    /* 先用新遥控器跑一遍，让"新遥控器独有"的字段有值 */
    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));
    vt13_encode(f_vt13, 1024U, 1024U, 1024U, 1024U, 2U, 1U, 1U, 1U,
                0x555U, 1U, 0, 0, 0, 0x15U, 0U);
    (void)VT13_Conversion(f_vt13, &internal, VT13_RX_LEN, &pack);
    CHECK_INT(pack.rc.switch_toggle, 2);
    CHECK_INT(pack.rc.mode_selection, LEFT_BUTTON_PRESS);

    /* 再切回 DR16：这些字段必须被清掉，否则上层 switch(mode_selection) 会拿到幽灵按键 */
    dr16_encode(f_dr16, 1024U, 1024U, 1024U, 1024U, 1U, 1U, 0, 0, 0, 0U, 0U, 0U);
    DR16_Conversion(f_dr16, &pack);

    CHECK_INT(pack.rc.switch_toggle, 0);
    CHECK_INT(pack.rc.pause_button, 0);
    CHECK_INT(pack.rc.left_button, 0);
    CHECK_INT(pack.rc.right_button, 0);
    CHECK_INT(pack.rc.trigger_button, 0);
    CHECK_INT(pack.rc.dial_wheel, 0);
    CHECK_INT(pack.mouse.press_mid, 0);
    CHECK_INT(pack.crc_16, 0);
}

static void case_dr16_frame_valid(void)
{
    uint8_t f[DR16_RX_LEN];

    /* 正常帧 */
    dr16_encode(f, 1684U, 364U, 1024U, 1300U, 1U, 3U, 0, 0, 0, 0U, 0U, 0U);
    CHECK_INT(DR16_Frame_Is_Valid(f), 1);

    /* 通道越界：噪声特征 */
    dr16_encode(f, 100U, 364U, 1024U, 1300U, 1U, 3U, 0, 0, 0, 0U, 0U, 0U);
    CHECK_INT(DR16_Frame_Is_Valid(f), 0);
    dr16_encode(f, 1684U, 364U, 1024U, 2000U, 1U, 3U, 0, 0, 0, 0U, 0U, 0U);
    CHECK_INT(DR16_Frame_Is_Valid(f), 0);

    /* 拨杆读到 0：没插遥控器 / 帧不完整 */
    dr16_encode(f, 1024U, 1024U, 1024U, 1024U, 0U, 3U, 0, 0, 0, 0U, 0U, 0U);
    CHECK_INT(DR16_Frame_Is_Valid(f), 0);
    dr16_encode(f, 1024U, 1024U, 1024U, 1024U, 1U, 0U, 0, 0, 0, 0U, 0U, 0U);
    CHECK_INT(DR16_Frame_Is_Valid(f), 0);

    /* 全 0xFF 噪声 / 空指针 */
    memset(f, 0xFF, sizeof(f));
    CHECK_INT(DR16_Frame_Is_Valid(f), 0);
    CHECK_INT(DR16_Frame_Is_Valid(NULL), 0);
}

/*==============================================================================
 * 三、VT13（新遥控器）
 *============================================================================*/

static void case_vt13_decode(void)
{
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;
    uint8_t f[VT13_RX_LEN];
    uint16_t crc_in_frame;

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    vt13_encode(f, 364U, 1684U, 1024U, 2047U, 2U, 1U, 0U, 1U,
                0x555U, 1U, 101, -202, 303, 0x15U, 0xA55AU);
    crc_in_frame = (uint16_t)(f[VT13_RX_LEN - 2U] | (f[VT13_RX_LEN - 1U] << 8));

    CHECK_INT(VT13_Conversion(f, &internal, VT13_RX_LEN, &pack), 1);

    CHECK_INT(pack.rc.ch0, 364);
    CHECK_INT(pack.rc.ch1, 1684);
    CHECK_INT(pack.rc.ch2, 1024);
    CHECK_INT(pack.rc.ch3, 2047);

    CHECK_INT(pack.rc.switch_toggle, 2);
    CHECK_INT(pack.rc.pause_button, 1);
    CHECK_INT(pack.rc.left_button, 0);
    CHECK_INT(pack.rc.right_button, 1);
    CHECK_INT(pack.rc.dial_wheel, 0x555);
    CHECK_INT(pack.rc.trigger_button, 1);

    /* 新遥控器没有 DR16 那种左右拨杆 */
    CHECK_INT(pack.rc.s1, 0);
    CHECK_INT(pack.rc.s2, 0);

    CHECK_INT(pack.mouse.x, 101);
    CHECK_INT(pack.mouse.y, -202);
    CHECK_INT(pack.mouse.z, 303);
    CHECK_INT(pack.mouse.press_l, 1);      /* flags bit0 */
    CHECK_INT(pack.mouse.press_r, 1);      /* flags bit2 */
    CHECK_INT(pack.mouse.press_mid, 1);    /* flags bit4 */

    CHECK_INT(pack.key.v, 0xA55A);
    CHECK_INT(pack.key.press_shift, 1);    /* 0xA55A: bit4 */
    CHECK_INT(pack.key.press_b, 1);        /*         bit15 */
    CHECK_INT(pack.key.press_w, 0);
    CHECK_INT(pack.key.press_a, 0);

    CHECK_INT(pack.crc_16, crc_in_frame);
    CHECK_INT(internal.cmdID, 0);          /* 遥控帧不带命令码 */
    CHECK_MEM(internal.new_rc_data, &f[2], VT13_RX_LEN - 2U);
}

static void case_vt13_mode_selection(void)
{
    /* 四个电平按键按优先级归一：左 > 右 > 中间 > 扳机 */
    static const struct
    {
        uint8_t left;
        uint8_t right;
        uint8_t pause;
        uint8_t trigger;
        uint8_t expect;
    } k_cases[] = {
        { 1U, 1U, 1U, 1U, LEFT_BUTTON_PRESS },
        { 0U, 1U, 1U, 1U, RIGHT_BUTTON_PRESS },
        { 0U, 0U, 1U, 1U, PAUSE_BUTTON_PRESS },
        { 0U, 0U, 0U, 1U, TRIGGER_BUTTON_PRESS },
        { 1U, 0U, 0U, 0U, LEFT_BUTTON_PRESS },
    };

    for (unsigned i = 0U; i < sizeof(k_cases) / sizeof(k_cases[0]); i++) {
        Remote_Pack_t pack;
        VT13_Rx_Struct internal;
        uint8_t f[VT13_RX_LEN];

        memset(&pack, 0, sizeof(pack));
        memset(&internal, 0, sizeof(internal));
        vt13_encode(f, 1024U, 1024U, 1024U, 1024U, 1U,
                    k_cases[i].pause, k_cases[i].left, k_cases[i].right,
                    0U, k_cases[i].trigger, 0, 0, 0, 0U, 0U);
        CHECK_INT(VT13_Conversion(f, &internal, VT13_RX_LEN, &pack), 1);
        CHECK_INT(pack.rc.mode_selection, k_cases[i].expect);
    }

    /* 全松开：保持上一次的值（上层靠它知道"最后按的是哪个键"） */
    {
        Remote_Pack_t pack;
        VT13_Rx_Struct internal;
        uint8_t f[VT13_RX_LEN];

        memset(&pack, 0, sizeof(pack));
        memset(&internal, 0, sizeof(internal));
        vt13_encode(f, 1024U, 1024U, 1024U, 1024U, 1U, 0U, 0U, 1U, 0U, 0U, 0, 0, 0, 0U, 0U);
        (void)VT13_Conversion(f, &internal, VT13_RX_LEN, &pack);
        CHECK_INT(pack.rc.mode_selection, RIGHT_BUTTON_PRESS);

        vt13_encode(f, 1024U, 1024U, 1024U, 1024U, 1U, 0U, 0U, 0U, 0U, 0U, 0, 0, 0, 0U, 0U);
        (void)VT13_Conversion(f, &internal, VT13_RX_LEN, &pack);
        CHECK_INT(pack.rc.mode_selection, RIGHT_BUTTON_PRESS);
    }
}

static void case_vt13_rejects_bad_frames(void)
{
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;
    uint8_t f[VT13_RX_LEN];
    uint8_t truncated[5] = { 0x00U, 0xA9U, 0x53U, 0x11U, 0x22U };

    /* CRC 错一字节：整帧丢弃，不许污染已有数据 */
    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));
    vt13_encode(f, 1234U, 777U, 555U, 444U, 1U, 1U, 1U, 1U,
                100U, 1U, 1U, 2U, 3U, 0x1FU, 0xFFFFU);
    f[VT13_RX_LEN - 1U] ^= 0x01U;

    pack.rc.ch0 = 900;
    pack.rc.ch1 = 901;
    CHECK_INT(VT13_Conversion(f, &internal, VT13_RX_LEN, &pack), 0);
    CHECK_INT(pack.rc.ch0, 900);
    CHECK_INT(pack.rc.ch1, 901);

    /* 帧头在但字节不够：滑过去，不许越界读 */
    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));
    pack.rc.ch0 = 910;
    CHECK_INT(VT13_Conversion(truncated, &internal, (uint16_t)sizeof(truncated), &pack), 0);
    CHECK_INT(pack.rc.ch0, 910);

    /* 空指针 */
    CHECK_INT(VT13_Conversion(NULL, &internal, 32U, &pack), 0);
    CHECK_INT(VT13_Conversion(f, NULL, 32U, &pack), 0);
    CHECK_INT(VT13_Conversion(f, &internal, 32U, NULL), 0);
}

/*==============================================================================
 * 四、0x0311 自定义控制器关节角度
 *============================================================================*/

static void case_arm_angles(void)
{
    static const float k_want[ARM_ANGLE_NUM] = { 0.0f, 1.5f, -2.25f, PI_F, -0.001f, 180.0f, 7.5f };
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;
    uint8_t frame[128];
    uint8_t payload[64];
    uint16_t total;

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    /* 1) 规范帧：数据段 60 字节，前 28 字节是 7 个 float */
    vt13_payload_from_floats(payload, sizeof(payload), k_want, ARM_ANGLE_NUM);
    total = image_link_encode(frame, IMAGE_LINK_CMD_CUSTOM_CTRL, payload,
                              IMAGE_LINK_CUSTOM_CTRL_LEN, IMAGE_LINK_CUSTOM_CTRL_LEN);
    CHECK_INT(total, IMAGE_LINK_CUSTOM_CTRL_LEN + 9U);
    CHECK_INT(VT13_Conversion(frame, &internal, total, &pack), 0);   /* 没有遥控帧 */
    CHECK_INT(pack.arm_angle.cnt, 1);
    for (unsigned i = 0U; i < ARM_ANGLE_NUM; i++) {
        CHECK_NEAR(pack.arm_angle.angle[i], k_want[i], 1e-5);
    }
    CHECK_INT(internal.cmdID, IMAGE_LINK_CMD_CUSTOM_CTRL);

    /* 2) 数据段刚好 28 字节也要能解（有的终端只发有效位） */
    total = image_link_encode(frame, IMAGE_LINK_CMD_CUSTOM_CTRL, payload,
                              ARM_ANGLE_NUM * 4U, ARM_ANGLE_NUM * 4U);
    CHECK_INT(VT13_Conversion(frame, &internal, total, &pack), 0);
    CHECK_INT(pack.arm_angle.cnt, 2);

    /* 3) 只给 27 字节：不够 7 个 float，整帧丢弃，旧值保持不变 */
    pack.arm_angle.angle[0] = 888.0f;
    pack.arm_angle.cnt      = 5U;
    total = image_link_encode(frame, IMAGE_LINK_CMD_CUSTOM_CTRL, payload, 27U, 27U);
    CHECK_INT(VT13_Conversion(frame, &internal, total, &pack), 0);
    CHECK_NEAR(pack.arm_angle.angle[0], 888.0, 1e-6);
    CHECK_INT(pack.arm_angle.cnt, 5);

    /* 4) 声明 28 但实到 27：DMA 把最后一字节切掉了，整帧不完整，必须拒绝 */
    total = image_link_encode(frame, IMAGE_LINK_CMD_CUSTOM_CTRL, payload, 27U, 28U);
    CHECK_INT(VT13_Conversion(frame, &internal, (uint16_t)(total - 1U), &pack), 0);
    CHECK_NEAR(pack.arm_angle.angle[0], 888.0, 1e-6);
    CHECK_INT(pack.arm_angle.cnt, 5);

    /* 5) 连帧头都没收全 */
    {
        uint8_t head[3] = { 0xA5U, 0x1EU, 0x00U };
        CHECK_INT(VT13_Conversion(head, &internal, (uint16_t)sizeof(head), &pack), 0);
        CHECK_NEAR(pack.arm_angle.angle[0], 888.0, 1e-6);
    }

    /* 6) 已废弃的旧命令字：整帧跳过，一个字段都不许动 */
    total = image_link_encode(frame, 0x0302U, payload, 30U, 30U);
    CHECK_INT(VT13_Conversion(frame, &internal, total, &pack), 0);
    CHECK_NEAR(pack.arm_angle.angle[0], 888.0, 1e-6);

    /* 7) 对端多发（声明 60 但只填了前 28）：只取前 28 字节，不越界 */
    memset(payload + ARM_ANGLE_NUM * 4U, 0xAB, 32U);
    total = image_link_encode(frame, IMAGE_LINK_CMD_CUSTOM_CTRL, payload,
                              IMAGE_LINK_CUSTOM_CTRL_LEN, IMAGE_LINK_CUSTOM_CTRL_LEN);
    CHECK_INT(total, IMAGE_LINK_CUSTOM_CTRL_LEN + 9U);
    CHECK_INT(VT13_Conversion(frame, &internal, total, &pack), 0);
    for (unsigned i = 0U; i < ARM_ANGLE_NUM; i++) {
        CHECK_NEAR(pack.arm_angle.angle[i], k_want[i], 1e-5);
    }
}

/*==============================================================================
 * 五、混流不错位（这条链路上最危险的一类 bug）
 *============================================================================*/

static void case_mixed_stream_no_desync(void)
{
    static uint8_t stream[1024];
    static uint8_t payload[IMAGE_LINK_CUSTOM_DATA_LEN];
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;
    uint8_t  fake_vt13[VT13_RX_LEN];
    uint16_t pos = 0U;
    const float angles[ARM_ANGLE_NUM] = { 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f };

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    /* ---- ① 0x0310 下行帧：300 字节数据段，中间埋一颗"看起来完全合法"的 VT13 帧。
     *      实现如果扫到 A9 53 就解，会把这颗假帧当成真遥控数据。
     *      正确做法是按帧头声明的长度整帧跳过。 ---- */
    memset(payload, 0, sizeof(payload));
    vt13_encode(fake_vt13, 2000U, 2000U, 2000U, 2000U, 3U, 1U, 1U, 1U,
                0x7FFU, 1U, 111, 222, 333, 0x1FU, 0xFFFFU);
    memcpy(&payload[100], fake_vt13, sizeof(fake_vt13));

    pos = image_link_encode(stream, IMAGE_LINK_CMD_CUSTOM_DATA, payload,
                            IMAGE_LINK_CUSTOM_DATA_LEN, IMAGE_LINK_CUSTOM_DATA_LEN);
    CHECK_INT(pos, IMAGE_LINK_CUSTOM_DATA_LEN + 9U);          /* 309 字节 */

    /* ---- ② 一帧 0x0311 关节角度 ---- */
    vt13_payload_from_floats(payload, sizeof(payload), angles, ARM_ANGLE_NUM);
    pos = (uint16_t)(pos + image_link_encode(&stream[pos], IMAGE_LINK_CMD_CUSTOM_CTRL,
                                             payload, IMAGE_LINK_CUSTOM_CTRL_LEN,
                                             IMAGE_LINK_CUSTOM_CTRL_LEN));

    /* ---- ③ 一帧真正的 VT13 遥控帧 ---- */
    vt13_encode(&stream[pos], 800U, 900U, 1000U, 1100U, 1U, 0U, 0U, 0U,
                0x123U, 0U, 1, 2, 3, 0x00U, 0x0001U);
    pos = (uint16_t)(pos + VT13_RX_LEN);

    /* 三个不同类型的帧一次喂进去：只有 ③ 算遥控帧 */
    CHECK_INT(VT13_Conversion(stream, &internal, pos, &pack), 1);

    CHECK_INT(pack.rc.ch0, 800);          /* 不是假帧的 2000 */
    CHECK_INT(pack.rc.ch3, 1100);
    CHECK_INT(pack.rc.switch_toggle, 1);  /* 不是假帧的 3 */
    CHECK_INT(pack.key.v, 0x0001);
    CHECK_INT(pack.arm_angle.cnt, 1);
    CHECK_NEAR(pack.arm_angle.angle[6], 0.7, 1e-5);
}

static void case_multiple_vt13_frames_counted(void)
{
    static uint8_t stream[256];
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;

    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    /* 一次收到 3 帧遥控数据：返回值必须是 3，上层据此刷新在线计时 */
    for (unsigned i = 0U; i < 3U; i++) {
        vt13_encode(&stream[i * VT13_RX_LEN], (uint16_t)(800U + i * 100U), 1024U, 1024U, 1024U, 1U,
                    0U, 0U, 0U, 0U, 0U, 0, 0, 0, 0U, 0U);
    }

    CHECK_INT(VT13_Conversion(stream, &internal, 3U * VT13_RX_LEN, &pack), 3);
    CHECK_INT(pack.rc.ch0, 1000);         /* 最后一帧生效 */
}

/*==============================================================================
 * 六、随机字节流
 *============================================================================*/

static void case_fuzz_noise(void)
{
    static uint8_t buf[512];
    Remote_Pack_t pack;
    VT13_Rx_Struct internal;
    uint8_t frames = 0U;

    test_rand_reset(0xDEADBEEFU);
    memset(&pack, 0, sizeof(pack));
    memset(&internal, 0, sizeof(internal));

    for (unsigned round = 0U; round < 500U; round++) {
        uint16_t len = (uint16_t)test_rand_range(1U, sizeof(buf));

        for (uint16_t i = 0U; i < len; i++) {
            buf[i] = (uint8_t)test_rand_next();
        }

        frames = VT13_Conversion(buf, &internal, len, &pack);

        /* 解出的帧数不可能超过"这段字节最多能装几帧" */
        CHECK(frames <= (len / VT13_RX_LEN) + 1U);

        /* 摇杆值永远在 11 bit 范围内，出现越界说明位拼接算错了 */
        CHECK(pack.rc.ch0 >= 0 && pack.rc.ch0 <= 2047);
        CHECK(pack.rc.ch3 >= 0 && pack.rc.ch3 <= 2047);
    }
}

static void case_fuzz_dr16_validity(void)
{
    uint8_t  buf[DR16_RX_LEN];
    unsigned accepted = 0U;
    const unsigned rounds = 4096U;

    test_rand_reset(0x1BADB002U);

    /* DR16_Frame_Is_Valid 是纯启发式（帧没有帧头也没有 CRC），
       不可能 100% 挡住噪声。这里给它的拒识能力定个下限：
       随机字节里四个通道都落在 200~1900、两个拨杆还都非 0 的比例约 1/4，
       所以拒识率必须稳定在 60% 以上。哪天有人把量程或拨杆判断删了，
       这条断言会立刻掉下来。 */
    for (unsigned round = 0U; round < rounds; round++) {
        for (unsigned i = 0U; i < DR16_RX_LEN; i++) {
            buf[i] = (uint8_t)test_rand_next();
        }
        accepted += DR16_Frame_Is_Valid(buf);
    }

    CHECK(accepted < (rounds * 40U) / 100U);

    /* 真帧必须 100% 通过 */
    for (unsigned round = 0U; round < 1000U; round++) {
        dr16_encode(buf,
                    (uint16_t)test_rand_range(364U, 1684U),
                    (uint16_t)test_rand_range(364U, 1684U),
                    (uint16_t)test_rand_range(364U, 1684U),
                    (uint16_t)test_rand_range(364U, 1684U),
                    (uint8_t)test_rand_range(1U, 3U),
                    (uint8_t)test_rand_range(1U, 3U),
                    0, 0, 0, 0U, 0U, 0U);
        CHECK_INT(DR16_Frame_Is_Valid(buf), 1);
    }
}

/*==============================================================================
 * 入口
 *============================================================================*/

int main(void)
{
    TEST_SUITE("remote link (DBUS / VT13 / 图传 0x0311)");

    TEST_CASE("DR16 通道、标准化与鼠标键盘")   { case_dr16_channels_and_deadband(); }
    TEST_CASE("DR16 死区边界")                  { case_dr16_deadband_edges(); }
    TEST_CASE("DR16 键盘位图展开为 16 个标志")  { case_dr16_key_bitmap_to_flags(); }
    TEST_CASE("DR16 清空新遥控器独有字段")      { case_dr16_clears_new_remote_fields(); }
    TEST_CASE("DR16 噪声帧拒识")                { case_dr16_frame_valid(); }
    TEST_CASE("VT13 通道、按键、鼠标、拨轮")    { case_vt13_decode(); }
    TEST_CASE("VT13 四键优先级与保持")          { case_vt13_mode_selection(); }
    TEST_CASE("VT13 坏帧与截断帧")              { case_vt13_rejects_bad_frames(); }
    TEST_CASE("0x0311 七个关节角度")            { case_arm_angles(); }
    TEST_CASE("混流不错位（0x0310 内埋假帧头）") { case_mixed_stream_no_desync(); }
    TEST_CASE("一次多帧返回正确计数")            { case_multiple_vt13_frames_counted(); }
    TEST_CASE("随机噪声流不越界")                { case_fuzz_noise(); }
    TEST_CASE("随机噪声过不了 DR16 量程校验")    { case_fuzz_dr16_validity(); }

    return TEST_DONE();
}
