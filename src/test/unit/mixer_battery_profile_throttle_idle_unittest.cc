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

// Regression test for battery-profile switching leaving cached throttle idle
// state stale in mixer.c and rc_curves.c:
//  - getThrottleIdleValue() cached throttleIdleValue on first call at boot
//    and never recomputed it when setBatteryProfile() switched profiles.
//  - motorValueWhenStopped, throttleRangeMin, and lookupThrottleRC[] also
//    stayed pinned to the previous profile's throttleIdle.
//  - As a result, setDesiredThrottle()'s NAV_MOTOR_STOP_OR_IDLE threshold
//    and fixed-wing autolaunch idle comparisons used the wrong profile's idle.

#include "gtest/gtest.h"

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "build/debug.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/control_profile.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_curves.h"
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
    void pgResetFn_controlProfiles(controlConfig_t *instance);
    extern const motorConfig_t pgResetTemplate_motorConfig;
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

extern "C" {
    navigationPosControl_t posControl = {};

    bool feature(uint32_t mask)
    {
        (void)mask;
        return false;
    }

    bool setConfigProfile(uint8_t profileIndex)
    {
        setControlProfile(profileIndex);
        return true;
    }

    timeMs_t millis(void) { return 0; }
    timeUs_t micros(void) { return 0; }
    void delay(timeMs_t ms) { (void)ms; }

    bool failsafeIsActive(void) { return false; }
    void beeper(beeperMode_e mode) { (void)mode; }

    uint16_t adcGetChannel(uint8_t channel) { (void)channel; return 0; }
    uint16_t fakeBattSensorGetVBat(void) { return 0; }
    uint16_t fakeBattSensorGetAmerperage(void) { return 0; }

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

    static int powerLimiterInitCalls = 0;
    static const batteryProfile_t *lastPowerLimiterInitProfile = nullptr;

    void powerLimiterInit(void)
    {
        powerLimiterInitCalls++;
        lastPowerLimiterInitProfile = currentBatteryProfile;
    }
}

namespace {

class BatteryProfileThrottleIdleTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        memset(motor, 0, sizeof(motor));
        memset(motor_disarmed, 0, sizeof(motor_disarmed));
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(axisPID, 0, sizeof(axisPID));

        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        currentMixerConfig.platformType = PLATFORM_AIRPLANE;
        currentMixerConfig.motorstopOnLow = false;

        // Provide one active motor so computeMotorCount() sets motorCount = 1
        memset(mixerProfiles_array(), 0, sizeof(mixerProfile_t) * MAX_MIXER_PROFILE_COUNT);
        mixerProfilesMutable(0)->MotorMixers[0].throttle = 1.0f;

        *motorConfigMutable() = pgResetTemplate_motorConfig;
        motorConfigMutable()->mincommand = 1000;

        pgResetFn_controlProfiles(*controlProfiles_array());
        controlProfilesMutable(0)->throttle.rcMid8 = 50;
        controlProfilesMutable(0)->throttle.rcExpo8 = 0;
        setControlProfile(0);

        pgResetFn_batteryProfiles(*batteryProfiles_array());

        batteryProfile_t *profile0 = batteryProfilesMutable(0);
        profile0->controlProfile = 0;
        profile0->motor.throttleIdle = 15.0f; // 1000 + 15% of 1000 = 1150
        profile0->motor.throttleScale = 1.0f;

        batteryProfile_t *profile1 = batteryProfilesMutable(1);
        profile1->controlProfile = 0;
        profile1->motor.throttleIdle = 5.0f;  // 1000 + 5% of 1000 = 1050
        profile1->motor.throttleScale = 1.0f;

        currentBatteryProfile = batteryProfiles(0);
        mixerInit();
        activateControlConfig();
        powerLimiterInitCalls = 0;
        lastPowerLimiterInitProfile = nullptr;
    }
};

TEST_F(BatteryProfileThrottleIdleTest, SwitchingBatteryProfileUpdatesThrottleIdleValue)
{
    ASSERT_EQ(1150, getThrottleIdleValue());

    setBatteryProfile(1);
    EXPECT_EQ(1050, getThrottleIdleValue());

    setBatteryProfile(0);
    EXPECT_EQ(1150, getThrottleIdleValue());
}

TEST_F(BatteryProfileThrottleIdleTest, SetDesiredThrottleUsesUpdatedProfileIdle)
{
    // Profile 0: idle = 1150 -> 1100 is below idle, so NAV_MOTOR_STOP_OR_IDLE is set
    DISABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    EXPECT_EQ(1100, setDesiredThrottle(1100, true));
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));

    // Switch to Profile 1: idle = 1050 -> 1100 is above idle, motor runs at 1100
    setBatteryProfile(1);
    DISABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    EXPECT_EQ(1100, setDesiredThrottle(1100, true));
    EXPECT_FALSE(STATE(NAV_MOTOR_STOP_OR_IDLE));

    // Values below Profile 1's idle (1050) still trigger NAV_MOTOR_STOP_OR_IDLE
    DISABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    EXPECT_EQ(1040, setDesiredThrottle(1040, true));
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));

    // Switch back to Profile 0: idle = 1150 -> 1100 triggers NAV_MOTOR_STOP_OR_IDLE again
    setBatteryProfile(0);
    DISABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    EXPECT_EQ(1100, setDesiredThrottle(1100, true));
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));
}

TEST_F(BatteryProfileThrottleIdleTest, SwitchingBatteryProfileUpdatesStoppedMotorOutputWithoutClobberingArmedMotor)
{
    ENABLE_ARMING_FLAG(ARMED);
    motor[0] = 1600;

    // Switching profile while armed must not overwrite live motor[] outputs directly
    setBatteryProfile(1);
    EXPECT_EQ(1600, motor[0]);

    // When NAV_MOTOR_STOP_OR_IDLE is active and motorstopOnLow is disabled,
    // mixTable() drives motor[0] to the updated profile's idle (1050, not stale 1150)
    ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
    mixTable(0.01f);
    EXPECT_EQ(1050, motor[0]);

    // With motorstopOnLow enabled, stopped motor output stays at mincommand (1000)
    currentMixerConfig.motorstopOnLow = true;
    setBatteryProfile(0);
    mixTable(0.01f);
    EXPECT_EQ(1000, motor[0]);
}

TEST_F(BatteryProfileThrottleIdleTest, SwitchingBatteryProfileRefreshesThrottleCurve)
{
    ASSERT_EQ(1150, rcLookupThrottle(0));
    ASSERT_EQ(1575, rcLookupThrottleMid());

    setBatteryProfile(1);
    EXPECT_EQ(1050, rcLookupThrottle(0));
    EXPECT_EQ(1525, rcLookupThrottleMid());

    setBatteryProfile(0);
    EXPECT_EQ(1150, rcLookupThrottle(0));
    EXPECT_EQ(1575, rcLookupThrottleMid());
}

TEST_F(BatteryProfileThrottleIdleTest, SwitchingBatteryProfileRefreshesPowerLimiter)
{
    ASSERT_EQ(0, powerLimiterInitCalls);

    setBatteryProfile(1);
    EXPECT_EQ(1, powerLimiterInitCalls);
    EXPECT_EQ(batteryProfiles(1), lastPowerLimiterInitProfile);

    setBatteryProfile(0);
    EXPECT_EQ(2, powerLimiterInitCalls);
    EXPECT_EQ(batteryProfiles(0), lastPowerLimiterInitProfile);
}

} // namespace
