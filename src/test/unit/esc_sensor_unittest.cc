/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 */

#include "gtest/gtest.h"

#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>

    #include "common/crc.h"
    #include "common/time.h"
    #include "common/utils.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "drivers/pwm_output.h"
    #include "drivers/serial.h"
    #include "fc/config.h"
    #include "fc/runtime_config.h"
    #include "flight/mixer.h"
    #include "io/serial.h"
    #include "sensors/esc_sensor.h"

    uint32_t stateFlags = 0;
    motorConfig_t motorConfig_System = {};
    motorConfig_t motorConfig_Copy = {};

    extern escSensorConfig_t escSensorConfig_System;
    extern const escSensorConfig_t pgResetTemplate_escSensorConfig;

    // Provided by esc_sensor_access.c
    void testEscSensorResetState(void);
    void testEscSensorResetBufferPosition(void);
    int testEscSensorDecodeFrame(void);
    int testEscSensorGetState(void);
    int testEscSensorGetCurrentMotor(void);
}

namespace {

// Must match enums in sensors/esc_sensor.c
constexpr int kFramePending = 0;
constexpr int kFrameComplete = 1;
constexpr int kFrameFailed = 2;

constexpr int kStateWaitStartup = 0;
constexpr int kStateReady = 1;
constexpr int kStateWaiting = 2;

std::deque<uint8_t> g_rxQueue;
int g_motorCount = 1;
std::vector<int> g_requestedMotors;
serialPortConfig_t g_serialPortConfig = {};
serialPort_t g_fakeSerialPort = {};

std::vector<uint8_t> buildEscFrame(uint8_t tempC, uint16_t voltageCv, uint16_t currentCa, uint16_t consumptionMah, uint16_t erpmLsb, bool corruptCrc = false)
{
    std::vector<uint8_t> frame(10, 0);
    frame[0] = tempC;
    frame[1] = (uint8_t)(voltageCv >> 8);
    frame[2] = (uint8_t)(voltageCv & 0xFF);
    frame[3] = (uint8_t)(currentCa >> 8);
    frame[4] = (uint8_t)(currentCa & 0xFF);
    frame[5] = (uint8_t)(consumptionMah >> 8);
    frame[6] = (uint8_t)(consumptionMah & 0xFF);
    frame[7] = (uint8_t)(erpmLsb >> 8);
    frame[8] = (uint8_t)(erpmLsb & 0xFF);
    uint8_t crc = crc8_update(0, frame.data(), 9);
    frame[9] = corruptCrc ? (uint8_t)(crc ^ 0xFF) : crc;
    return frame;
}

void pushBytes(const std::vector<uint8_t> &bytes, size_t offset = 0, size_t count = SIZE_MAX)
{
    const size_t end = (count == SIZE_MAX || offset + count > bytes.size()) ? bytes.size() : (offset + count);
    for (size_t i = offset; i < end; i++) {
        g_rxQueue.push_back(bytes[i]);
    }
}

} // namespace

extern "C" {

uint8_t getMotorCount(void)
{
    return (uint8_t)g_motorCount;
}

bool feature(uint32_t mask)
{
    return (mask == FEATURE_PWM_OUTPUT_ENABLE);
}

serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
{
    if (function == FUNCTION_ESCSERIAL) {
        return &g_serialPortConfig;
    }
    return nullptr;
}

serialPort_t *openSerialPort(
    serialPortIdentifier_e identifier,
    serialPortFunction_e function,
    serialReceiveCallbackPtr callback,
    void *rxCallbackData,
    uint32_t baudrate,
    portMode_t mode,
    portOptions_t options)
{
    UNUSED(identifier);
    UNUSED(function);
    UNUSED(callback);
    UNUSED(rxCallbackData);
    UNUSED(baudrate);
    UNUSED(mode);
    UNUSED(options);
    return &g_fakeSerialPort;
}

uint32_t serialRxBytesWaiting(const serialPort_t *instance)
{
    UNUSED(instance);
    return (uint32_t)g_rxQueue.size();
}

uint8_t serialRead(serialPort_t *instance)
{
    UNUSED(instance);
    if (g_rxQueue.empty()) {
        return 0;
    }
    uint8_t c = g_rxQueue.front();
    g_rxQueue.pop_front();
    return c;
}

void pwmRequestMotorTelemetry(int motorIndex)
{
    g_requestedMotors.push_back(motorIndex);
}

} // extern "C"

namespace {

class EscSensorDecodeTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        testEscSensorResetState();
        g_rxQueue.clear();
        g_requestedMotors.clear();
        g_motorCount = 1;
        stateFlags = 0;

        memset(&motorConfig_System, 0, sizeof(motorConfig_System));
        motorConfig_System.motorPoleCount = 14;

        escSensorConfig_System = pgResetTemplate_escSensorConfig;
        escSensorConfig_System.listenOnly = 0;

        ASSERT_TRUE(escSensorInitialize());
    }
};

TEST_F(EscSensorDecodeTest, DecodeFrameReturnsPendingThenCompleteForValidFrame)
{
    const auto frame = buildEscFrame(42, 1680, 1234, 500, 1400, false);

    // Feed first 5 bytes -> incomplete frame must return PENDING
    pushBytes(frame, 0, 5);
    EXPECT_EQ(testEscSensorDecodeFrame(), kFramePending);

    // Feed remaining 5 bytes -> valid CRC must return COMPLETE and populate telemetry
    pushBytes(frame, 5, 5);
    EXPECT_EQ(testEscSensorDecodeFrame(), kFrameComplete);

    const escSensorData_t *data = getEscTelemetry(0);
    ASSERT_NE(data, nullptr);
    EXPECT_EQ(data->dataAge, 0);
    EXPECT_EQ(data->temperature, 42);
    EXPECT_EQ(data->voltage, 1680);
    EXPECT_EQ(data->current, 1234);
    EXPECT_EQ(data->rpm, 20000u);  // 1400 * 100 / (14 / 2)
}

TEST_F(EscSensorDecodeTest, DecodeFrameReturnsFailedForBadCrc)
{
    // Seed valid telemetry first
    const auto goodFrame = buildEscFrame(35, 1520, 800, 100, 700, false);
    pushBytes(goodFrame);
    ASSERT_EQ(testEscSensorDecodeFrame(), kFrameComplete);

    // Feed corrupted frame: must return ESC_SENSOR_FRAME_FAILED (2), not true/1 (COMPLETE)
    testEscSensorResetBufferPosition();
    const auto badFrame = buildEscFrame(99, 9999, 9999, 999, 9999, true);
    pushBytes(badFrame);
    EXPECT_EQ(testEscSensorDecodeFrame(), kFrameFailed);

    // Prior valid telemetry must remain untouched
    const escSensorData_t *data = getEscTelemetry(0);
    EXPECT_EQ(data->temperature, 35);
    EXPECT_EQ(data->voltage, 1520);
    EXPECT_EQ(data->current, 800);
}

TEST_F(EscSensorDecodeTest, UpdateStateMachineIncrementsDataAgeOnBadCrc)
{
    EXPECT_EQ(testEscSensorGetState(), kStateWaitStartup);

    // Boot startup period (ESC_BOOTTIME_MS = 5000 ms)
    escSensorUpdate(6000ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateReady);

    // Request telemetry for motor 0
    escSensorUpdate(6010ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateWaiting);
    ASSERT_EQ(g_requestedMotors.size(), 1u);
    EXPECT_EQ(g_requestedMotors[0], 0);

    // Deliver a valid frame -> dataAge resets to 0 and state returns to READY
    const auto goodFrame = buildEscFrame(42, 1680, 1234, 500, 1400, false);
    pushBytes(goodFrame);
    escSensorUpdate(6020ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateReady);
    EXPECT_EQ(getEscTelemetry(0)->dataAge, 0);
    ASSERT_NE(escSensorGetData(), nullptr);
    EXPECT_EQ(escSensorGetData()->temperature, 42);

    // Start next request
    escSensorUpdate(6030ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateWaiting);

    // Partial frame stays WAITING and leaves dataAge unchanged
    const auto badFrame = buildEscFrame(88, 2222, 3333, 444, 2100, true);
    pushBytes(badFrame, 0, 4);
    escSensorUpdate(6040ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateWaiting);
    EXPECT_EQ(getEscTelemetry(0)->dataAge, 0);

    // Rest of bad-CRC frame arrives well before 50 ms timeout:
    // state machine must hit ESC_SENSOR_FRAME_FAILED, increment dataAge, and return to READY
    pushBytes(badFrame, 4, 6);
    escSensorUpdate(6050ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateReady);
    EXPECT_EQ(getEscTelemetry(0)->dataAge, 1);
    EXPECT_EQ(getEscTelemetry(0)->temperature, 42);

    // A second bad-CRC frame increments dataAge again
    escSensorUpdate(6060ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateWaiting);
    pushBytes(badFrame);
    escSensorUpdate(6070ULL * 1000ULL);
    EXPECT_EQ(testEscSensorGetState(), kStateReady);
    EXPECT_EQ(getEscTelemetry(0)->dataAge, 2);
}

} // namespace
