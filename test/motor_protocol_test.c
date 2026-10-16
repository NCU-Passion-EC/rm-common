#include <stdint.h>
#include <string.h>

#include "DM4310.h"
#include "GM6020.h"
#include "M3508.h"
#include "test.h"

#define TEST_PI 3.14159265358979f

typedef struct {
    uint16_t id;
    uint8_t data[8];
} captured_can_frame_t;

static captured_can_frame_t captured_frames[8];
static unsigned int captured_frame_count;
static int bus_result;

int RM_Bus_Send(void *handle, uint16_t std_id, const uint8_t data[8])
{
    (void)handle;

    if (captured_frame_count < (sizeof(captured_frames) / sizeof(captured_frames[0]))) {
        captured_frames[captured_frame_count].id = std_id;
        memcpy(captured_frames[captured_frame_count].data, data, 8U);
        captured_frame_count++;
    }

    return bus_result;
}

static void reset_bus(void)
{
    memset(captured_frames, 0, sizeof(captured_frames));
    captured_frame_count = 0U;
    bus_result = 0;
}

static void assert_last_id(uint16_t expected_id)
{
    TEST_ASSERT_EQ_INT(captured_frame_count, 1);
    TEST_ASSERT_EQ_U16(captured_frames[0].id, expected_id);
}

static void assert_last_data(const uint8_t expected[8])
{
    for (unsigned int index = 0U; index < 8U; index++) {
        TEST_ASSERT_EQ_U16(captured_frames[0].data[index], expected[index]);
    }
}

static uint16_t encode_unsigned(float value, float minimum, float maximum, uint8_t bits)
{
    float clamped = value < minimum ? minimum : (value > maximum ? maximum : value);
    float normalized = (clamped - minimum) / (maximum - minimum);
    return (uint16_t)(normalized * (float)((1U << bits) - 1U));
}

static void encode_dm_feedback(uint8_t frame[8], uint8_t id, uint8_t error,
                               float position, float velocity, float torque,
                               uint8_t mos_temperature, uint8_t coil_temperature)
{
    uint16_t position_code = encode_unsigned(position, -TEST_PI, TEST_PI, 16U);
    uint16_t velocity_code = encode_unsigned(velocity, -30.0f, 30.0f, 12U);
    uint16_t torque_code = encode_unsigned(torque, -10.0f, 10.0f, 12U);

    frame[0] = (uint8_t)((error << 4U) | id);
    frame[1] = (uint8_t)(position_code >> 8U);
    frame[2] = (uint8_t)position_code;
    frame[3] = (uint8_t)(velocity_code >> 4U);
    frame[4] = (uint8_t)(((velocity_code & 0x0FU) << 4U) | (torque_code >> 8U));
    frame[5] = (uint8_t)torque_code;
    frame[6] = mos_temperature;
    frame[7] = coil_temperature;
}

static void test_m3508(void)
{
    const uint8_t expected_current[8] = {0x12U, 0x34U, 0xFFU, 0xFEU, 0x40U, 0x00U, 0xC0U, 0x00U};
    const uint8_t expected_torque[8] = {0x10U, 0x00U, 0xF0U, 0x00U, 0x40U, 0x00U, 0xC0U, 0x00U};
    uint8_t feedback[8] = {0x00U, 0x64U, 0xFFU, 0x88U, 0x03U, 0xE8U, 0x2AU, 0x00U};
    M3508_motor_measure_t motor;

    reset_bus();
    M3508_Current_Control((void *)0x1234U, 0x200, 0x1234, -2, 16385, -16385);
    assert_last_id(0x200U);
    assert_last_data(expected_current);

    reset_bus();
    M3508_Torque_Control(NULL, 0x1FF, 1.5f, -1.5f, 100.0f, -100.0f);
    assert_last_id(0x1FFU);
    assert_last_data(expected_torque);

    memset(&motor, 0, sizeof(motor));
    M3508_Conversion(&motor, feedback);
    TEST_ASSERT_EQ_U16(motor.angle, 100U);
    TEST_ASSERT_EQ_INT(motor.speed_rpm, -120);
    TEST_ASSERT_EQ_INT(motor.real_current, 1000);
    TEST_ASSERT_EQ_U16(motor.temperature, 42U);
    TEST_ASSERT_NEAR(motor.speed_rad, -120.0f * 2.0f * TEST_PI / 60.0f, 1e-5f);
    TEST_ASSERT_NEAR(motor.output_torque,
                     1000.0f * M3508_CURRENT_MAPPING * M3508_TQRQUE_CONST_WITHBOX,
                     1e-6f);
    TEST_ASSERT_NEAR(motor.output_total_angle_rad, 0.0f, 1e-6f);

    feedback[0] = 0x1FU;
    feedback[1] = 0x40U;
    M3508_Conversion(&motor, feedback);
    TEST_ASSERT_EQ_U16(motor.angle, 8000U);
    TEST_ASSERT_EQ_INT(motor.round_cnt, -1);
    TEST_ASSERT_NEAR(motor.total_angle, -292, 1e-6f);
}

static void test_gm6020(void)
{
    const uint8_t expected_current[8] = {0x40U, 0x00U, 0xC0U, 0x00U, 0x12U, 0x34U, 0xFFU, 0xFEU};
    const uint8_t expected_torque[8] = {0x40U, 0x00U, 0xC0U, 0x00U, 0x40U, 0x00U, 0xC0U, 0x00U};
    uint8_t feedback[8] = {0x20U, 0x00U, 0x00U, 0x78U, 0x07U, 0xD0U, 0x3CU, 0x00U};
    GM6020_motor_measure_t motor;

    reset_bus();
    GM6020_Current_Control(NULL, 0x1FF, 16385, -16385, 0x1234, -2);
    assert_last_id(0x1FFU);
    assert_last_data(expected_current);

    reset_bus();
    GM6020_Torque_Control(NULL, 0x200, GM6020_MAX_TORQUE, -GM6020_MAX_TORQUE, 10.0f, -10.0f);
    assert_last_id(0x200U);
    assert_last_data(expected_torque);

    memset(&motor, 0, sizeof(motor));
    GM6020_Conversion(&motor, feedback);
    TEST_ASSERT_EQ_U16(motor.angle, 8192U);
    TEST_ASSERT_EQ_INT(motor.speed_rpm, 120);
    TEST_ASSERT_EQ_INT(motor.given_current, 2000);
    TEST_ASSERT_EQ_U16(motor.temperature, 60U);
    TEST_ASSERT_NEAR(motor.total_angle_rad, 0.0f, 1e-6f);
    TEST_ASSERT_NEAR(motor.speed_rad, 120.0f / 9.54929659f, 1e-5f);
}

static void test_dm4310(void)
{
    const uint8_t minimum_frame[8] = {0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
    const uint8_t maximum_frame[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
    uint8_t command_frame[8] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0x00U};
    uint8_t feedback[8] = {0xA3U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x2CU, 0x38U};
    DM4310_Pack_t pack;

    reset_bus();
    TEST_ASSERT_EQ_INT(DM4310_MIT_Control(NULL, 0x12U, -10.0f, -40.0f, -100.0f, -10.0f, -20.0f), 0);
    assert_last_id(0x12U);
    assert_last_data(minimum_frame);

    reset_bus();
    TEST_ASSERT_EQ_INT(DM4310_MIT_Control(NULL, 0x12U, 10.0f, 40.0f, 1000.0f, 10.0f, 20.0f), 0);
    assert_last_id(0x12U);
    assert_last_data(maximum_frame);

    reset_bus();
    bus_result = -7;
    TEST_ASSERT_EQ_INT(DM4310_MIT_Control(NULL, 0x12U, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f), -7);

    reset_bus();
    DM4310_Enable(NULL, 0x12U);
    command_frame[7] = 0xFCU;
    assert_last_id(0x12U);
    assert_last_data(command_frame);

    reset_bus();
    DM4310_Disable(NULL, 0x12U);
    command_frame[7] = 0xFDU;
    assert_last_id(0x12U);
    assert_last_data(command_frame);

    reset_bus();
    DM4310_SetZeroPosition(NULL, 0x12U);
    command_frame[7] = 0xFEU;
    assert_last_id(0x12U);
    assert_last_data(command_frame);

    reset_bus();
    DM4310_ClearError(NULL, 0x12U);
    command_frame[7] = 0xFBU;
    assert_last_id(0x12U);
    assert_last_data(command_frame);

    memset(&pack, 0, sizeof(pack));
    encode_dm_feedback(feedback, 3U, 10U, 1.0f, -2.0f, 3.0f, 44U, 56U);
    DM4310_Conversion(&pack, feedback);
    TEST_ASSERT_EQ_INT(pack.ID, 3);
    TEST_ASSERT_EQ_INT(pack.Error, 10);
    TEST_ASSERT_NEAR(pack.Pos, 1.0f, 0.001f);
    TEST_ASSERT_NEAR(pack.Vel, -2.0f, 0.01f);
    TEST_ASSERT_NEAR(pack.Tor, 3.0f, 0.01f);
    TEST_ASSERT_NEAR(pack.Tmos, 44.0f, 1e-6f);
    TEST_ASSERT_NEAR(pack.Tcoil, 56.0f, 1e-6f);

    encode_dm_feedback(feedback, 3U, 0U, -3.0f, 0.0f, 0.0f, 45U, 57U);
    DM4310_Conversion(&pack, feedback);
    TEST_ASSERT_EQ_INT(pack.cnt, 1);
    TEST_ASSERT_NEAR(pack.Pos_Total, pack.Pos + 2.0f * TEST_PI, 1e-6f);
}

int main(void)
{
    test_m3508();
    test_gm6020();
    test_dm4310();
    return test_finish("motor-protocol");
}
