#include <stdint.h>
#include <string.h>

#include "crc_check.h"
#include "remote_data.h"
#include "test.h"

static void encode_dr16(uint8_t frame[DR16_RX_LEN], uint16_t ch0, uint16_t ch1,
                        uint16_t ch2, uint16_t ch3, uint8_t s1, uint8_t s2,
                        int16_t mouse_x, int16_t mouse_y, int16_t mouse_z,
                        uint8_t mouse_left, uint8_t mouse_right, uint16_t keys)
{
    memset(frame, 0, DR16_RX_LEN);

    frame[0] = (uint8_t)ch0;
    frame[1] = (uint8_t)((ch0 >> 8U) | ((ch1 & 0x1FU) << 3U));
    frame[2] = (uint8_t)((ch1 >> 5U) | ((ch2 & 0x03U) << 6U));
    frame[3] = (uint8_t)(ch2 >> 2U);
    frame[4] = (uint8_t)((ch2 >> 10U) | ((ch3 & 0x7FU) << 1U));
    frame[5] = (uint8_t)((ch3 >> 7U) | ((s2 & 0x03U) << 4U) | ((s1 & 0x03U) << 6U));
    frame[6] = (uint8_t)mouse_x;
    frame[7] = (uint8_t)((uint16_t)mouse_x >> 8U);
    frame[8] = (uint8_t)mouse_y;
    frame[9] = (uint8_t)((uint16_t)mouse_y >> 8U);
    frame[10] = (uint8_t)mouse_z;
    frame[11] = (uint8_t)((uint16_t)mouse_z >> 8U);
    frame[12] = mouse_left;
    frame[13] = mouse_right;
    frame[14] = (uint8_t)keys;
    frame[15] = (uint8_t)(keys >> 8U);
}

static void encode_vt13(uint8_t frame[VT13_RX_LEN], uint16_t ch0, uint16_t ch1,
                        uint16_t ch2, uint16_t ch3, uint8_t toggle, uint8_t pause,
                        uint8_t left_button, uint8_t right_button, uint16_t dial,
                        uint8_t trigger, int16_t mouse_x, int16_t mouse_y,
                        int16_t mouse_z, uint8_t mouse_flags, uint16_t keys)
{
    uint8_t *payload = frame + 2;

    memset(frame, 0, VT13_RX_LEN);
    frame[0] = 0xA9U;
    frame[1] = 0x53U;

    payload[0] = (uint8_t)ch0;
    payload[1] = (uint8_t)((ch0 >> 8U) | ((ch1 & 0x1FU) << 3U));
    payload[2] = (uint8_t)((ch1 >> 5U) | ((ch2 & 0x03U) << 6U));
    payload[3] = (uint8_t)(ch2 >> 2U);
    payload[4] = (uint8_t)((ch2 >> 10U) | ((ch3 & 0x7FU) << 1U));
    payload[5] = (uint8_t)((ch3 >> 7U) | ((toggle & 0x03U) << 4U) |
                           ((pause & 0x01U) << 6U) | ((left_button & 0x01U) << 7U));
    payload[6] = (uint8_t)(right_button | ((dial & 0x7FU) << 1U));
    payload[7] = (uint8_t)(((dial >> 7U) & 0x0FU) | ((trigger & 0x01U) << 4U));
    payload[8] = (uint8_t)mouse_x;
    payload[9] = (uint8_t)((uint16_t)mouse_x >> 8U);
    payload[10] = (uint8_t)mouse_y;
    payload[11] = (uint8_t)((uint16_t)mouse_y >> 8U);
    payload[12] = (uint8_t)mouse_z;
    payload[13] = (uint8_t)((uint16_t)mouse_z >> 8U);
    payload[14] = mouse_flags;
    payload[15] = (uint8_t)keys;
    payload[16] = (uint8_t)(keys >> 8U);
    payload[17] = 0x00U;
    payload[18] = 0x00U;

    Append_CRC16_Check_Sum(frame, VT13_RX_LEN);
}

static uint16_t encode_image_link(uint8_t frame[48], uint16_t command_id,
                                  const uint8_t *payload, uint16_t payload_length,
                                  uint16_t declared_length)
{
    uint16_t frame_length = (uint16_t)(LEN_HEADER + LEN_CMDID + payload_length + LEN_TAIL);

    memset(frame, 0, 48U);
    frame[0] = 0xA5U;
    frame[1] = (uint8_t)declared_length;
    frame[2] = (uint8_t)(declared_length >> 8U);
    frame[3] = 0x01U;
    frame[5] = (uint8_t)command_id;
    frame[6] = (uint8_t)(command_id >> 8U);
    memcpy(frame + LEN_HEADER + LEN_CMDID, payload, payload_length);

    Append_CRC8_Check_Sum(frame, LEN_HEADER);
    Append_CRC16_Check_Sum(frame, frame_length);
    return frame_length;
}

static void test_dr16(void)
{
    Remote_Pack_t pack;
    uint8_t frame[DR16_RX_LEN];

    memset(&pack, 0, sizeof(pack));
    encode_dr16(frame, 1684U, 364U, 1300U, 1026U, 3U, 2U,
                -123, 456, -789, 1U, 1U, 0x5AA5U);
    DR16_Conversion(frame, &pack);

    TEST_ASSERT_EQ_INT(pack.rc.ch0, 1684);
    TEST_ASSERT_EQ_INT(pack.rc.ch1, 364);
    TEST_ASSERT_EQ_INT(pack.rc.ch2, 1300);
    TEST_ASSERT_EQ_INT(pack.rc.ch3, 1024);
    TEST_ASSERT_EQ_INT(pack.rc.s1, 3);
    TEST_ASSERT_EQ_INT(pack.rc.s2, 2);
    TEST_ASSERT_NEAR(pack.rc.std_ch0, 1.0f, 1e-6f);
    TEST_ASSERT_NEAR(pack.rc.std_ch1, -1.0f, 1e-6f);
    TEST_ASSERT_NEAR(pack.rc.std_ch3, 0.0f, 1e-6f);
    TEST_ASSERT_EQ_INT(pack.mouse.x, -123);
    TEST_ASSERT_EQ_INT(pack.mouse.y, 456);
    TEST_ASSERT_EQ_INT(pack.mouse.z, -789);
    TEST_ASSERT_EQ_INT(pack.mouse.press_l, 1);
    TEST_ASSERT_EQ_INT(pack.mouse.press_r, 1);
    TEST_ASSERT_EQ_U16(pack.key.v, 0x5AA5U);
}

static void test_vt13(void)
{
    Remote_Pack_t pack;
    VT13_Rx_Struct customization;
    uint8_t frame[VT13_RX_LEN];
    uint8_t framed_stream[4 + VT13_RX_LEN];
    uint16_t encoded_crc;

    memset(&pack, 0, sizeof(pack));
    memset(&customization, 0, sizeof(customization));
    encode_vt13(frame, 364U, 1684U, 1024U, 2047U, 2U, 1U, 0U, 1U,
                0x555U, 1U, 101, -202, 303, 0x15U, 0xA55AU);
    encoded_crc = (uint16_t)(frame[VT13_RX_LEN - 2U] |
                             (frame[VT13_RX_LEN - 1U] << 8U));
    VT13_Conversion(frame, &customization, VT13_RX_LEN, &pack);

    TEST_ASSERT_EQ_INT(pack.rc.ch0, 364);
    TEST_ASSERT_EQ_INT(pack.rc.ch1, 1684);
    TEST_ASSERT_EQ_INT(pack.rc.ch2, 1024);
    TEST_ASSERT_EQ_INT(pack.rc.ch3, 2047);
    TEST_ASSERT_EQ_INT(pack.rc.switch_toggle, 2);
    TEST_ASSERT_EQ_INT(pack.rc.pause_button, 1);
    TEST_ASSERT_EQ_INT(pack.rc.left_button, 0);
    TEST_ASSERT_EQ_INT(pack.rc.right_button, 1);
    TEST_ASSERT_EQ_INT(pack.rc.dial_wheel, 0x555);
    TEST_ASSERT_EQ_INT(pack.rc.trigger_button, 1);
    TEST_ASSERT_EQ_INT(pack.mouse.x, 101);
    TEST_ASSERT_EQ_INT(pack.mouse.y, -202);
    TEST_ASSERT_EQ_INT(pack.mouse.z, 303);
    TEST_ASSERT_EQ_INT(pack.mouse.press_l, 1);
    TEST_ASSERT_EQ_INT(pack.mouse.press_r, 1);
    TEST_ASSERT_EQ_INT(pack.mouse.press_mid, 1);
    TEST_ASSERT_EQ_U16(pack.key.v, 0xA55AU);
    TEST_ASSERT_EQ_INT(pack.mouse.new_press_w, 0);
    TEST_ASSERT_EQ_INT(pack.mouse.new_press_a, 0);
    TEST_ASSERT_EQ_INT(pack.mouse.new_press_shift, 1);
    TEST_ASSERT_EQ_INT(pack.mouse.new_press_b, 1);
    TEST_ASSERT_EQ_U16(pack.crc_16, encoded_crc);
    TEST_ASSERT_EQ_INT(pack.rc.mode_selection, RIGHT_BUTTON_PRESS);

    memset(&pack, 0, sizeof(pack));
    memset(&customization, 0, sizeof(customization));
    memset(framed_stream, 0x33U, sizeof(framed_stream));
    framed_stream[0] = 0x00U;
    framed_stream[1] = 0xFFU;
    memcpy(framed_stream + 2U, frame, VT13_RX_LEN);
    VT13_Conversion(framed_stream, &customization, sizeof(framed_stream), &pack);
    TEST_ASSERT_EQ_INT(pack.rc.ch0, 364);
    TEST_ASSERT_EQ_INT(pack.rc.ch1, 1684);
    TEST_ASSERT_EQ_U16(pack.crc_16, encoded_crc);
}

static void test_image_link(void)
{
    Remote_Pack_t pack;
    VT13_Rx_Struct customization;
    uint8_t frame[48];
    uint8_t payload[30] = {0};
    uint8_t truncated_header[3] = {0xA5U, 0x1EU, 0x00U};
    uint16_t frame_length;

    memset(&pack, 0, sizeof(pack));
    memset(&customization, 0, sizeof(customization));
    payload[0] = 0x34U;
    payload[1] = 0x12U;
    payload[2] = 0xFEU;
    payload[3] = 0xFFU;
    payload[4] = 0x21U;
    payload[5] = 0x00U;
    payload[6] = 0x01U;
    payload[7] = 0x01U;
    payload[8] = 0x01U;
    payload[9] = 0x01U;
    frame_length = encode_image_link(frame, 0x0304U, payload, 12U, 12U);
    VT13_Conversion(frame, &customization, (uint8_t)frame_length, &pack);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.x, 0x1234);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.y, -2);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.z, 33);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.press_l, 1);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.press_r, 1);
    TEST_ASSERT_EQ_U16(customization.mousekey_struct.key.v, 0x0101U);

    memset(payload, 0, sizeof(payload));
    payload[0] = 0x64U;
    payload[4] = 0x38U;
    payload[5] = 0xFFU;
    payload[6] = 0xFFU;
    payload[7] = 0xFFU;
    payload[8] = 0x2CU;
    payload[9] = 0x01U;
    payload[12] = 0x70U;
    payload[13] = 0xFEU;
    payload[14] = 0xFFU;
    payload[15] = 0xFFU;
    payload[16] = 0xF4U;
    payload[17] = 0x01U;
    payload[20] = 0x07U;
    frame_length = encode_image_link(frame, 0x0302U, payload, 30U, 30U);
    VT13_Conversion(frame, &customization, (uint8_t)frame_length, &pack);
    TEST_ASSERT_EQ_INT(customization.joints_value[0], 100);
    TEST_ASSERT_EQ_INT(customization.joints_value[1], -200);
    TEST_ASSERT_EQ_INT(customization.joints_value[2], 300);
    TEST_ASSERT_EQ_INT(customization.joints_value[3], -400);
    TEST_ASSERT_EQ_INT(customization.joints_value[4], 500);
    TEST_ASSERT_EQ_INT(customization.state, 7);

    memset(&customization, 0, sizeof(customization));
    customization.mousekey_struct.mouse.x = 777;
    customization.joints_value[0] = 888;

    frame_length = encode_image_link(frame, 0x0304U, payload, 1U, 1U);
    VT13_Conversion(frame, &customization, (uint8_t)frame_length, &pack);
    TEST_ASSERT_EQ_INT(customization.mousekey_struct.mouse.x, 777);

    frame_length = encode_image_link(frame, 0x0302U, payload, 3U, 3U);
    VT13_Conversion(frame, &customization, (uint8_t)frame_length, &pack);
    TEST_ASSERT_EQ_INT(customization.joints_value[0], 888);

    frame_length = encode_image_link(frame, 0x0302U, payload, 3U, 30U);
    VT13_Conversion(frame, &customization, (uint8_t)frame_length, &pack);
    TEST_ASSERT_EQ_INT(customization.joints_value[0], 888);

    VT13_Conversion(truncated_header, &customization, sizeof(truncated_header), &pack);
    TEST_ASSERT_EQ_INT(customization.joints_value[0], 888);
}

static void test_vt13_faults(void)
{
    Remote_Pack_t pack;
    VT13_Rx_Struct customization;
    uint8_t frame[VT13_RX_LEN];
    uint8_t truncated[5] = {0x00U, 0xA9U, 0x53U, 0x11U, 0x22U};

    memset(&pack, 0, sizeof(pack));
    memset(&customization, 0, sizeof(customization));
    encode_vt13(frame, 1234U, 777U, 555U, 444U, 1U, 1U, 1U, 1U,
                100U, 1U, 1U, 2U, 3U, 0x1FU, 0xFFFFU);
    frame[VT13_RX_LEN - 1U] ^= 0x01U;

    pack.rc.ch0 = 900;
    pack.rc.ch1 = 901;
    VT13_Conversion(frame, &customization, VT13_RX_LEN, &pack);
    TEST_ASSERT_EQ_INT(pack.rc.ch0, 900);
    TEST_ASSERT_EQ_INT(pack.rc.ch1, 901);

    memset(&pack, 0, sizeof(pack));
    memset(&customization, 0, sizeof(customization));
    pack.rc.ch0 = 910;
    VT13_Conversion(truncated, &customization, sizeof(truncated), &pack);
    TEST_ASSERT_EQ_INT(pack.rc.ch0, 910);
}

int main(void)
{
    test_dr16();
    test_vt13();
    test_image_link();
    test_vt13_faults();
    return test_finish("remote-protocol");
}
