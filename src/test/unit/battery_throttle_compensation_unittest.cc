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

// Regression tests for battery throttle compensation div-by-zero / NaN / +Inf
// and stale batteryFullVoltage on BATTERY_NOT_PRESENT transitions:
// 1. batteryUpdate() must reset batteryFullVoltage = 0 when transitioning to
//    BATTERY_NOT_PRESENT.
// 2. calculateThrottleCompensationFactor() must return 1.0f whenever
//    batteryState == BATTERY_NOT_PRESENT, batteryFullVoltage == 0, or
//    sagCompensatedVBat == 0, preventing NaN/+Inf from causing mixTable()'s
//    MIN(..., throttleRangeMax) to jump to 100% full throttle at 0% stick.

#include <cmath>

#include "gtest/gtest.h"

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "build/build_config.h"
    #include "build/debug.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "flight/mixer.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"
    #include "io/beeper.h"
    #include "navigation/navigation.h"
    #include "programming/logic_condition.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"
}

extern "C" {
    PG_REGISTER_ARRAY(mixerProfile_t, MAX_MIXER_PROFILE_COUNT, mixerProfiles, PG_MIXER_PROFILE, 1);
    PG_REGISTER(rcControlsConfig_t, rcControlsConfig, PG_RC_CONTROLS_CONFIG, 0);

    void pgResetFn_batteryProfiles(batteryProfile_t *instance);
    extern const batteryMetersConfig_t pgResetTemplate_batteryMetersConfig;
    extern uint16_t batteryFullVoltage;
}

extern "C" {
    mixerConfig_t currentMixerConfig;
    bool isMixerTransitionMixing = false;

    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;

    int16_t rcCommand[4] = {};
    int16_t axisPID[FLIGHT_DYNAMICS_INDEX_COUNT] = {};

    uint64_t logicConditionsGlobalFlags = 0;
    int logicConditionValuesByType[LOGIC_CONDITION_LAST] = {};

    systemConfig_t systemConfig_System = {};
    systemConfig_t systemConfig_Copy = {};
    navConfig_t navConfig_System = {};
    navConfig_t navConfig_Copy = {};

    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    simulatorData_t simulatorData = {};
}

typedef int navigationFSMStateFlags_t;
typedef struct navigationPosControl_s {
    int navState;
} navigationPosControl_t;

static uint32_t fakeFeatures = 0;
static timeUs_t fakeTimeUs = 0;
static uint16_t fakeVbat = 0;
static uint16_t fakeAmperage = 0;

extern "C" {
    navigationPosControl_t posControl = {};

    bool feature(uint32_t mask)
    {
        return (fakeFeatures & mask) != 0;
    }

    bool setConfigProfile(uint8_t profileIndex)
    {
        (void)profileIndex;
        return true;
    }

    timeMs_t millis(void) { return fakeTimeUs / 1000; }
    timeUs_t micros(void) { return fakeTimeUs; }
    void delay(timeMs_t ms) { (void)ms; }

    bool failsafeIsActive(void) { return false; }
    void beeper(beeperMode_e mode) { (void)mode; }

    uint16_t adcGetChannel(uint8_t channel) { (void)channel; return 0; }
    uint16_t fakeBattSensorGetVBat(void) { return fakeVbat; }
    uint16_t fakeBattSensorGetAmerperage(void) { return fakeAmperage; }

    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return 0; }
    bool throttleStickIsLow(void) { return false; }

    bool navigationRequiresAutoThrottleMode(void) { return false; }
    bool navigationIsFlyingAutonomousMode(void) { return false; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
    int16_t rxGetChannelValue(unsigned channelNumber) { (void)channelNumber; return 1500; }

    float getThrottleScale(float globalThrottleScale) { return globalThrottleScale; }

    float getFlightTime(void) { return 0.0f; }
    uint32_t getFlyingEnergy(void) { return 0; }
    uint32_t getTotalTravelDistance(void) { return 0; }
}

namespace {

class BatteryThrottleCompensationTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        fakeFeatures = FEATURE_VBAT | FEATURE_CURRENT_METER | FEATURE_THR_VBAT_COMP;
        fakeTimeUs = 1000;
        fakeVbat = 0;
        fakeAmperage = 0;

        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(axisPID, 0, sizeof(axisPID));
        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        currentMixerConfig.platformType = PLATFORM_MULTIROTOR;
        memset(&systemConfig_System, 0, sizeof(systemConfig_System));
        memset(&navConfig_System, 0, sizeof(navConfig_System));

        pgResetFn_batteryProfiles(*batteryProfiles_array());
        *batteryMetersConfigMutable() = pgResetTemplate_batteryMetersConfig;
        currentBatteryProfile = batteryProfiles(0);

        batteryMetersConfigMutable()->voltage.type = VOLTAGE_SENSOR_FAKE;
        batteryMetersConfigMutable()->current.type = CURRENT_SENSOR_FAKE;
        batteryMetersConfigMutable()->voltageSource = BAT_VOLTAGE_SAG_COMP;
        batteryMetersConfigMutable()->throttle_compensation_weight = 1.0f;

        currentBatteryProfileMutable->cells = 4;
        currentBatteryProfileMutable->voltage.cellDetect = 425;
        currentBatteryProfileMutable->voltage.cellMax = 420;
        currentBatteryProfileMutable->voltage.cellWarning = 350;
        currentBatteryProfileMutable->voltage.cellMin = 330;
        currentBatteryProfileMutable->motor.throttleIdle = 15.0f;
        currentBatteryProfileMutable->motor.throttleScale = 1.0f;
        currentBatteryProfileMutable->motor.throttleRateLimiter = 0;

        memset(primaryMotorMixerMutable(0), 0, sizeof(motorMixer_t) * MAX_SUPPORTED_MOTORS);
        primaryMotorMixerMutable(0)->throttle = 1.0f;
        motorConfigMutable()->mincommand = 1000;

        // Drain any file-static voltage/sag state left over by a previous test.
        for (int i = 0; i < 20; i++) {
            batteryUpdate(10000000);
        }
        sagCompensatedVBatUpdate(fakeTimeUs, 1000000);
        batteryInit();
        mixerInit();
    }

    void connectBattery(uint16_t voltageCentiVolts)
    {
        fakeVbat = voltageCentiVolts;
        // First update filters vbat above VBATT_PRESENT_THRESHOLD while NOT_PRESENT.
        for (int i = 0; i < 10; i++) {
            batteryUpdate(10000000);
            if (getBatteryRawVoltage() > 220) {
                break;
            }
        }
        // Latch batteryConnectedTime, then advance past VBATT_STABLE_DELAY (40 us).
        batteryUpdate(10000);
        fakeTimeUs += 100;
        batteryUpdate(10000);
    }

    void disconnectBattery(uint16_t residualCentiVolts)
    {
        fakeVbat = residualCentiVolts;
        for (int i = 0; i < 20; i++) {
            batteryUpdate(10000000);
        }
    }
};

TEST_F(BatteryThrottleCompensationTest, ReturnsUnityWhenBatteryNotPresent)
{
    ASSERT_EQ(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(0u, getBatterySagCompensatedVoltage());
    ASSERT_EQ(0u, batteryFullVoltage);

    batteryMetersConfigMutable()->throttle_compensation_weight = 1.0f;
    float factor = calculateThrottleCompensationFactor();
    EXPECT_TRUE(std::isfinite(factor));
    EXPECT_FLOAT_EQ(1.0f, factor);

    // Even with weight == 0, 0.0f / 0.0f * 0.0f would evaluate to NaN without the guard.
    batteryMetersConfigMutable()->throttle_compensation_weight = 0.0f;
    factor = calculateThrottleCompensationFactor();
    EXPECT_TRUE(std::isfinite(factor));
    EXPECT_FLOAT_EQ(1.0f, factor);
}

TEST_F(BatteryThrottleCompensationTest, ReturnsUnityBeforeSagCompensatedVBatInitialized)
{
    connectBattery(1600);
    ASSERT_NE(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(1680u, batteryFullVoltage);
    ASSERT_EQ(0u, getBatterySagCompensatedVoltage());

    const float factor = calculateThrottleCompensationFactor();
    EXPECT_TRUE(std::isfinite(factor));
    EXPECT_FLOAT_EQ(1.0f, factor);
}

TEST_F(BatteryThrottleCompensationTest, DisconnectResetsFullVoltageAndReturnsUnity)
{
    connectBattery(1600);
    ASSERT_NE(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(1680u, batteryFullVoltage);

    fakeTimeUs += 20000;
    sagCompensatedVBatUpdate(fakeTimeUs, 20000);
    ASSERT_GT(getBatterySagCompensatedVoltage(), 0u);

    // Disconnect to residual voltage below VBATT_PRESENT_THRESHOLD (220).
    disconnectBattery(150);
    ASSERT_EQ(BATTERY_NOT_PRESENT, getBatteryState());
    EXPECT_EQ(0u, batteryFullVoltage);

    fakeTimeUs += 20000;
    sagCompensatedVBatUpdate(fakeTimeUs, 20000);
    EXPECT_FLOAT_EQ(1.0f, calculateThrottleCompensationFactor());

    // Drop completely to 0V so sagCompensatedVBat == 0 as well.
    disconnectBattery(0);
    fakeTimeUs += 20000;
    sagCompensatedVBatUpdate(fakeTimeUs, 20000);
    ASSERT_EQ(0u, getBatterySagCompensatedVoltage());
    EXPECT_EQ(0u, batteryFullVoltage);

    const float factor = calculateThrottleCompensationFactor();
    EXPECT_TRUE(std::isfinite(factor));
    EXPECT_FLOAT_EQ(1.0f, factor);
}

TEST_F(BatteryThrottleCompensationTest, ReturnsUnityWhenCellMaxIsZero)
{
    currentBatteryProfileMutable->voltage.cellMax = 0;
    connectBattery(1500);
    ASSERT_NE(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(0u, batteryFullVoltage);

    fakeTimeUs += 20000;
    sagCompensatedVBatUpdate(fakeTimeUs, 20000);
    ASSERT_GT(getBatterySagCompensatedVoltage(), 0u);

    EXPECT_FLOAT_EQ(1.0f, calculateThrottleCompensationFactor());
}

TEST_F(BatteryThrottleCompensationTest, ComputesExpectedFactorForConnectedBattery)
{
    connectBattery(1400);
    ASSERT_NE(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(1680u, batteryFullVoltage);

    fakeTimeUs += 20000;
    sagCompensatedVBatUpdate(fakeTimeUs, 20000);
    const uint16_t sagVbat = getBatterySagCompensatedVoltage();
    ASSERT_EQ(1400u, sagVbat);

    batteryMetersConfigMutable()->throttle_compensation_weight = 1.0f;
    EXPECT_NEAR(1680.0f / 1400.0f, calculateThrottleCompensationFactor(), 1e-5f);

    batteryMetersConfigMutable()->throttle_compensation_weight = 0.5f;
    EXPECT_NEAR(1.0f + (1680.0f / 1400.0f - 1.0f) * 0.5f, calculateThrottleCompensationFactor(), 1e-5f);

    batteryMetersConfigMutable()->throttle_compensation_weight = 0.0f;
    EXPECT_FLOAT_EQ(1.0f, calculateThrottleCompensationFactor());
}

TEST_F(BatteryThrottleCompensationTest, MixerZeroThrottleDoesNotRunAwayWhenBatteryNotPresent)
{
    ASSERT_EQ(BATTERY_NOT_PRESENT, getBatteryState());
    ASSERT_EQ(0u, getBatterySagCompensatedVoltage());

    const int idleThrottle = getThrottleIdleValue();
    armingFlags = ARMED;
    rcCommand[THROTTLE] = idleThrottle;

    // Weight = 1.0f
    batteryMetersConfigMutable()->throttle_compensation_weight = 1.0f;
    mixTable(0.01f);
    EXPECT_EQ(idleThrottle, mixerThrottleCommand);
    EXPECT_EQ(idleThrottle, motor[0]);

    // Weight = 0.0f (0/0 still produced NaN -> MIN(NaN, max) == max before fix)
    batteryMetersConfigMutable()->throttle_compensation_weight = 0.0f;
    mixTable(0.01f);
    EXPECT_EQ(idleThrottle, mixerThrottleCommand);
    EXPECT_EQ(idleThrottle, motor[0]);
}

} // namespace
