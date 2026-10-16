#include <stdint.h>

#include "crc_check.h"
#include "test.h"

static uint8_t crc8_reference(const uint8_t *data, uint32_t length)
{
    uint8_t crc = 0xFFU;

    for (uint32_t index = 0U; index < length; index++) {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x01U) != 0U ? (uint8_t)((crc >> 1U) ^ 0x8CU) : (uint8_t)(crc >> 1U);
        }
    }

    return crc;
}

static uint16_t crc16_reference(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t index = 0U; index < length; index++) {
        crc ^= data[index];
        for (uint8_t bit = 0U; bit < 8U; bit++) {
            crc = (crc & 0x0001U) != 0U ? (uint16_t)((crc >> 1U) ^ 0x8408U) : (uint16_t)(crc >> 1U);
        }
    }

    return crc;
}

int main(void)
{
    uint8_t crc8_frame[8] = {0xA5U, 0x02U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U, 0x00U};
    uint8_t crc16_frame[10] = {0xA9U, 0x53U, 0x10U, 0x20U, 0x30U, 0x40U, 0x50U, 0x60U, 0x00U, 0x00U};

    Append_CRC8_Check_Sum(crc8_frame, sizeof(crc8_frame));
    TEST_ASSERT_EQ_U16(crc8_frame[sizeof(crc8_frame) - 1U],
                       crc8_reference(crc8_frame, sizeof(crc8_frame) - 1U));
    TEST_ASSERT_TRUE(Verify_CRC8_Check_Sum(crc8_frame, sizeof(crc8_frame)));

    crc8_frame[2] ^= 0x01U;
    TEST_ASSERT_TRUE(!Verify_CRC8_Check_Sum(crc8_frame, sizeof(crc8_frame)));
    crc8_frame[2] ^= 0x01U;

    Append_CRC16_Check_Sum(crc16_frame, sizeof(crc16_frame));
    TEST_ASSERT_EQ_U16((uint16_t)(crc16_frame[8] | (crc16_frame[9] << 8)),
                       crc16_reference(crc16_frame, sizeof(crc16_frame) - 2U));
    TEST_ASSERT_TRUE(Verify_CRC16_Check_Sum(crc16_frame, sizeof(crc16_frame)));

    crc16_frame[4] ^= 0x80U;
    TEST_ASSERT_TRUE(!Verify_CRC16_Check_Sum(crc16_frame, sizeof(crc16_frame)));
    crc16_frame[4] ^= 0x80U;

    TEST_ASSERT_TRUE(!Verify_CRC8_Check_Sum(NULL, 0U));
    TEST_ASSERT_TRUE(!Verify_CRC8_Check_Sum(crc8_frame, 1U));
    TEST_ASSERT_TRUE(!Verify_CRC16_Check_Sum(NULL, 0U));
    TEST_ASSERT_TRUE(!Verify_CRC16_Check_Sum(crc16_frame, 2U));

    return test_finish("crc");
}
