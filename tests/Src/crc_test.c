/**
 ******************************************************************************
 * @file    crc_test.c
 * @brief   CRC 校验（utility/crc_check.c）在环测试
 ******************************************************************************
 * @note    公共仓里有两套 CRC 实现：
 *            utility/crc_check.c         —— 帧头 CRC8 / 帧尾 CRC16
 *            protocol/rm_referee_protocol.c —— 自有查表副本
 *          两套实现必须给出完全一致的结果，否则同一条数据在解包和组包时
 *          会被判成"校验失败"，而且这种不一致极难在板子上看出来。
 *
 *          所以这里三层对拍：
 *            1) 逐位参考实现（不看任何查表，纯按多项式算）；
 *            2) 两套实现互相比对；
 *            3) 篡改检测（任何一位被改都必须报错）。
 ******************************************************************************
 */
#include <stdint.h>

#include "crc_check.h"
#include "rm_referee_protocol.h"
#include "test.h"

/*==============================================================================
 * 逐位参考实现
 *============================================================================*/

static uint8_t ref_crc8(const uint8_t *data, uint32_t len, uint8_t init)
{
    uint8_t crc = init;

    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = ((crc & 0x01U) != 0U) ? (uint8_t)((crc >> 1U) ^ 0x8CU)
                                        : (uint8_t)(crc >> 1U);
        }
    }
    return crc;
}

static uint16_t ref_crc16(const uint8_t *data, uint32_t len, uint16_t init)
{
    uint16_t crc = init;

    for (uint32_t i = 0U; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0U; b < 8U; b++) {
            crc = ((crc & 0x0001U) != 0U) ? (uint16_t)((crc >> 1U) ^ 0x8408U)
                                          : (uint16_t)(crc >> 1U);
        }
    }
    return crc;
}

/*==============================================================================
 * 用例
 *============================================================================*/

static void case_crc8_matches_reference(void)
{
    static uint8_t buf[256];
    unsigned round;

    test_rand_reset(0xC8C8C8U);

    for (round = 0U; round < 64U; round++) {
        uint32_t len = test_rand_below((uint32_t)sizeof(buf) + 1U);

        for (uint32_t i = 0U; i < len; i++) {
            buf[i] = (uint8_t)test_rand_next();
        }

        /* 裁判系统协议规定 CRC8 初值 0xFF（不是常见的 0x00） */
        CHECK_INT(Get_CRC8_Check_Sum(buf, len, 0xFFU), ref_crc8(buf, len, 0xFFU));
        /* 两套实现互相比对 */
        CHECK_INT(Get_CRC8_Check_Sum(buf, len, 0xFFU), RM_CRC8_Get(buf, len));
    }
}

static void case_crc16_matches_reference(void)
{
    static uint8_t buf[256];
    unsigned round;

    test_rand_reset(0xC16C16U);

    for (round = 0U; round < 64U; round++) {
        uint32_t len = test_rand_below((uint32_t)sizeof(buf) + 1U);

        for (uint32_t i = 0U; i < len; i++) {
            buf[i] = (uint8_t)test_rand_next();
        }

        CHECK_INT(Get_CRC16_Check_Sum(buf, len, 0xFFFFU), ref_crc16(buf, len, 0xFFFFU));
        CHECK_INT(Get_CRC16_Check_Sum(buf, len, 0xFFFFU), RM_CRC16_Get(buf, len));
    }
}

static void case_append_verify(void)
{
    uint8_t frame[10] = { 0xA5U, 0x02U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x00U, 0x00U, 0x00U };
    uint8_t copy[10];

    /* Append 就是把算出来的值写到指定位置，且约定"长度含校验位本身" */
    Append_CRC8_Check_Sum(frame, 8U);
    CHECK_INT(frame[7], ref_crc8(frame, 7U, 0xFFU));
    CHECK_INT(Verify_CRC8_Check_Sum(frame, 8U), 1);

    Append_CRC16_Check_Sum(frame, 10U);
    CHECK_INT(frame[8], ref_crc16(frame, 8U, 0xFFFFU) & 0xFFU);        /* 低字节在前 */
    CHECK_INT(frame[9], (ref_crc16(frame, 8U, 0xFFFFU) >> 8) & 0xFFU);
    CHECK_INT(Verify_CRC16_Check_Sum(frame, 10U), 1);

    /* 两套实现的 Append 结果必须逐字节相同 */
    memcpy(copy, frame, sizeof(frame));
    memset(&copy[7], 0, 3U);
    RM_CRC8_Append(copy, 8U);
    RM_CRC16_Append(copy, 10U);
    CHECK_INT(copy[7], frame[7]);
    CHECK_INT(copy[8], frame[8]);
    CHECK_INT(copy[9], frame[9]);
}

static void case_tamper_detection(void)
{
    uint8_t frame[16];

    for (uint32_t i = 0U; i < sizeof(frame); i++) {
        frame[i] = (uint8_t)(i * 7U + 3U);
    }

    Append_CRC8_Check_Sum(frame, 5U);
    Append_CRC16_Check_Sum(frame, sizeof(frame));
    CHECK_INT(Verify_CRC16_Check_Sum(frame, sizeof(frame)), 1);

    /* 数据段任意一字节翻一位都必须被发现 */
    for (uint32_t i = 0U; i < sizeof(frame) - 2U; i++) {
        frame[i] ^= 0x01U;
        CHECK_INT(Verify_CRC16_Check_Sum(frame, sizeof(frame)), 0);
        frame[i] ^= 0x01U;
    }

    /* 校验位自己翻一位也要被发现 */
    frame[sizeof(frame) - 1U] ^= 0x80U;
    CHECK_INT(Verify_CRC16_Check_Sum(frame, sizeof(frame)), 0);
    frame[sizeof(frame) - 1U] ^= 0x80U;
    CHECK_INT(Verify_CRC16_Check_Sum(frame, sizeof(frame)), 1);

    /* 帧头 CRC8 同样要能发现篡改 */
    frame[2] ^= 0x10U;
    CHECK_INT(Verify_CRC8_Check_Sum(frame, 5U), 0);
    frame[2] ^= 0x10U;
    CHECK_INT(Verify_CRC8_Check_Sum(frame, 5U), 1);
}

static void case_defensive_args(void)
{
    uint8_t frame[8] = { 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U };

    /* 长度不足/空指针：一律判失败，绝不允许"越界读之后返回 1" */
    CHECK_INT(Verify_CRC8_Check_Sum(NULL, 4U), 0);
    CHECK_INT(Verify_CRC8_Check_Sum(frame, 0U), 0);
    CHECK_INT(Verify_CRC8_Check_Sum(frame, 1U), 0);
    CHECK_INT(Verify_CRC16_Check_Sum(NULL, 8U), 0);
    CHECK_INT(Verify_CRC16_Check_Sum(frame, 2U), 0);
    CHECK_INT(Verify_CRC16_Check_Sum(frame, 0U), 0);

    /* 两套实现的行为也要一致 */
    CHECK_INT(RM_CRC8_Verify(NULL), 0);
    CHECK_INT(RM_CRC16_Verify(NULL, 16U), 0);
    CHECK_INT(RM_CRC16_Verify(frame, 2U), 0);
}

int main(void)
{
    TEST_SUITE("crc (CRC8/CRC16 双实现对拍)");

    TEST_CASE("CRC8 与逐位参考一致")     { case_crc8_matches_reference(); }
    TEST_CASE("CRC16 与逐位参考一致")    { case_crc16_matches_reference(); }
    TEST_CASE("Append/Verify 与字节序")  { case_append_verify(); }
    TEST_CASE("单比特篡改检测")          { case_tamper_detection(); }
    TEST_CASE("参数防御")                { case_defensive_args(); }

    return TEST_DONE();
}
