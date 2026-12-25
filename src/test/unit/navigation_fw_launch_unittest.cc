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

// Regression tests for fixed-wing autolaunch idle boundary and state cleanup:
//  1. WAIT_THROTTLE must compare launch_idle_throttle >= getThrottleIdleValue()
//     to match mixer.c:setDesiredThrottle()'s strict `<` threshold so an exact
//     boundary value enters the idle delay/wiggle/spinup sequence instead of
//     jumping straight to WAIT_DETECTION and spinning the motor immediately.
//  2. idleMotorAboutToStart must be cleared on resetFixedWingLaunchController()
//     and on throttle-low abort from IDLE_MOTOR_DELAY so stale warning beeper
//     state does not leak across aborts or retries.
//  3. IDLE_MOTOR_DELAY must not call applyThrottleIdleLogic(true) before
//     checking timer expiry, avoiding leaking NAV_MOTOR_STOP_OR_IDLE onto the
//     transition tick into MOTOR_IDLE.

#include "gtest/gtest.h"

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "io/beeper.h"
    #include "io/gps.h"
    #include "navigation/navigation.h"
    #include "navigation/navigation_private.h"
    #include "sensors/battery.h"
    #include "sensors/gyro.h"
}

namespace {
// Mirror fixedWingLaunchState_t ordinals from navigation_fw_launch.c
constexpr uint8_t LAUNCH_STATE_WAIT_THROTTLE    = 0;
constexpr uint8_t LAUNCH_STATE_IDLE_WIGGLE_WAIT = 1;
constexpr uint8_t LAUNCH_STATE_IDLE_MOTOR_DELAY = 2;
constexpr uint8_t LAUNCH_STATE_MOTOR_IDLE       = 3;
constexpr uint8_t LAUNCH_STATE_WAIT_DETECTION   = 4;

int mockThrottleIdleValue = 1080;
bool mockThrottleLow = true;
beeperMode_e lastBeeperMode = BEEPER_SILENCE;
batteryProfile_t mockBatteryProfile;
} // namespace

extern "C" {
    PG_REGISTER(navConfig_t, navConfig, PG_NAV_CONFIG, 0);
    PG_REGISTER_PROFILE(pidProfile_t, pidProfile, PG_PID_PROFILE, 0);

    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    int16_t rcCommand[4] = {};

    const batteryProfile_t *currentBatteryProfile = &mockBatteryProfile;
    navigationPosControl_t posControl = {};
    fpVector3_t imuMeasuredRotationBF = {};
    fpVector3_t imuMeasuredAccelBF = {};
    gpsSolutionData_t gpsSol = {};

    int getThrottleIdleValue(void)
    {
        return mockThrottleIdleValue;
    }

    uint16_t setDesiredThrottle(uint16_t throttle, bool allowMotorStop)
    {
        const uint16_t idle = getThrottleIdleValue();
        if (allowMotorStop && throttle < idle) {
            ENABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
            return throttle;
        }
        return constrain(throttle, idle, 2000);
    }

    bool throttleStickIsLow(void)
    {
        return mockThrottleLow;
    }

    float calculateCosTiltAngle(void)
    {
        return 1.0f;
    }

    int16_t gyroRateDps(int axis)
    {
        (void)axis;
        return 0;
    }

    float getEstimatedActualPosition(int axis)
    {
        (void)axis;
        return 0.0f;
    }

    float getTakeoffAltitude(void)
    {
        return 0.0f;
    }

    bool isRollPitchStickDeflected(uint8_t deadband)
    {
        (void)deadband;
        return false;
    }

    bool isFixedWingFlying(void)
    {
        return false;
    }

    void pidResetErrorAccumulators(void)
    {
    }

    void pidResetTPAFilter(void)
    {
    }

    int16_t pidAngleToRcCommand(float angleDeciDegrees, int16_t maxInclination)
    {
        (void)angleDeciDegrees;
        (void)maxInclination;
        return 0;
    }

    bool isGPSHeadingValid(void)
    {
        return false;
    }

    void beeper(beeperMode_e mode)
    {
        lastBeeperMode = mode;
    }
}

namespace {

class FixedWingLaunchTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        stateFlags = 0;
        flightModeFlags = 0;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(&posControl, 0, sizeof(posControl));
        memset(&imuMeasuredRotationBF, 0, sizeof(imuMeasuredRotationBF));
        memset(&imuMeasuredAccelBF, 0, sizeof(imuMeasuredAccelBF));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&mockBatteryProfile, 0, sizeof(mockBatteryProfile));
        memset(navConfigMutable(), 0, sizeof(navConfig_t));
        memset(pidProfileMutable(), 0, sizeof(pidProfile_t));

        currentBatteryProfile = &mockBatteryProfile;
        mockThrottleIdleValue = 1080;
        mockThrottleLow = true;
        lastBeeperMode = BEEPER_SILENCE;

        pidProfileMutable()->max_angle_inclination[FD_PITCH] = 600;
        navConfigMutable()->fw.launch_climb_angle = 18;
        navConfigMutable()->fw.launch_max_angle = 45;
        navConfigMutable()->fw.launch_idle_motor_timer = 10000;
        navConfigMutable()->fw.launch_wiggle_wake_idle = 0;
        navConfigMutable()->fw.launch_manual_throttle = 0;
        mockBatteryProfile.nav.fw.launch_throttle = 1700;
        mockBatteryProfile.nav.fw.launch_idle_throttle = 1080;

        resetFixedWingLaunchController(0);
    }

    void runLaunchTick(timeUs_t nowUs)
    {
        // Mirrors navigation.c clearing NAV_MOTOR_STOP_OR_IDLE each cycle before running controllers
        DISABLE_STATE(NAV_MOTOR_STOP_OR_IDLE);
        applyFixedWingLaunchController(nowUs);
    }
};

TEST_F(FixedWingLaunchTest, LaunchIdleThrottleEqualToMixerIdleEntersIdleState)
{
    mockThrottleIdleValue = 1080;
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1080;
    navConfigMutable()->fw.launch_idle_motor_timer = 10000;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 0;

    mockThrottleLow = false;
    runLaunchTick(1000000);

    EXPECT_EQ(LAUNCH_STATE_IDLE_MOTOR_DELAY, fixedWingLaunchStatus());
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));

    // Also verify wiggle-wait path when timer is 0 and wiggle-to-wake is enabled
    navConfigMutable()->fw.launch_idle_motor_timer = 0;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 1;
    resetFixedWingLaunchController(2000000);

    runLaunchTick(2100000);
    EXPECT_EQ(LAUNCH_STATE_IDLE_WIGGLE_WAIT, fixedWingLaunchStatus());
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));
}

TEST_F(FixedWingLaunchTest, LaunchIdleThrottleBelowMixerIdleSkipsToWaitDetection)
{
    mockThrottleIdleValue = 1080;
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1000;
    navConfigMutable()->fw.launch_idle_motor_timer = 10000;

    mockThrottleLow = false;
    runLaunchTick(1000000);

    EXPECT_EQ(LAUNCH_STATE_WAIT_DETECTION, fixedWingLaunchStatus());
    EXPECT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));
}

TEST_F(FixedWingLaunchTest, IdleMotorAboutToStartClearedOnThrottleLowAbort)
{
    mockThrottleIdleValue = 1080;
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1200;
    navConfigMutable()->fw.launch_idle_motor_timer = 10000;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 0;

    // Enter IDLE_MOTOR_DELAY at t = 1s
    mockThrottleLow = false;
    runLaunchTick(1000000);
    ASSERT_EQ(LAUNCH_STATE_IDLE_MOTOR_DELAY, fixedWingLaunchStatus());
    ASSERT_EQ(BEEPER_LAUNCH_MODE_ENABLED, lastBeeperMode);

    // Advance into the final 5 seconds (< 5000ms remaining) so warning beeper activates
    runLaunchTick(7000000);
    ASSERT_EQ(LAUNCH_STATE_IDLE_MOTOR_DELAY, fixedWingLaunchStatus());
    ASSERT_EQ(BEEPER_LAUNCH_MODE_IDLE_START, lastBeeperMode);

    // Abort back to WAIT_THROTTLE via throttle-low
    mockThrottleLow = true;
    runLaunchTick(7100000);
    ASSERT_EQ(LAUNCH_STATE_WAIT_THROTTLE, fixedWingLaunchStatus());
    ASSERT_EQ(BEEPER_LAUNCH_MODE_LOW_THROTTLE, lastBeeperMode);

    // Re-enter an idle-wait state that does not overwrite idleMotorAboutToStart;
    // the stale warning beeper flag must already have been cleared on abort.
    navConfigMutable()->fw.launch_idle_motor_timer = 0;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 1;
    mockThrottleLow = false;
    runLaunchTick(7200000);

    EXPECT_EQ(LAUNCH_STATE_IDLE_WIGGLE_WAIT, fixedWingLaunchStatus());
    EXPECT_EQ(BEEPER_LAUNCH_MODE_ENABLED, lastBeeperMode);
}

TEST_F(FixedWingLaunchTest, IdleMotorAboutToStartClearedOnReset)
{
    mockThrottleIdleValue = 1080;
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1200;
    navConfigMutable()->fw.launch_idle_motor_timer = 10000;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 0;

    mockThrottleLow = false;
    runLaunchTick(1000000);
    runLaunchTick(7000000);
    ASSERT_EQ(LAUNCH_STATE_IDLE_MOTOR_DELAY, fixedWingLaunchStatus());
    ASSERT_EQ(BEEPER_LAUNCH_MODE_IDLE_START, lastBeeperMode);

    // Reset controller and enter WAIT_DETECTION directly (which does not touch idleMotorAboutToStart)
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1000;
    resetFixedWingLaunchController(8000000);
    runLaunchTick(8100000);

    EXPECT_EQ(LAUNCH_STATE_WAIT_DETECTION, fixedWingLaunchStatus());
    EXPECT_EQ(BEEPER_LAUNCH_MODE_ENABLED, lastBeeperMode);
}

TEST_F(FixedWingLaunchTest, IdleMotorDelayExpiryDoesNotLeakMotorStopOntoTransitionTick)
{
    mockThrottleIdleValue = 1080;
    mockBatteryProfile.nav.fw.launch_idle_throttle = 1200;
    navConfigMutable()->fw.launch_idle_motor_timer = 5000;
    navConfigMutable()->fw.launch_wiggle_wake_idle = 0;

    // Enter IDLE_MOTOR_DELAY at t = 1s
    mockThrottleLow = false;
    runLaunchTick(1000000);
    ASSERT_EQ(LAUNCH_STATE_IDLE_MOTOR_DELAY, fixedWingLaunchStatus());
    ASSERT_TRUE(STATE(NAV_MOTOR_STOP_OR_IDLE));

    // Expire delay (> 5000ms elapsed): transitions into MOTOR_IDLE on this tick
    // without leaking NAV_MOTOR_STOP_OR_IDLE from IDLE_MOTOR_DELAY
    runLaunchTick(7000000);
    EXPECT_EQ(LAUNCH_STATE_MOTOR_IDLE, fixedWingLaunchStatus());
    EXPECT_FALSE(STATE(NAV_MOTOR_STOP_OR_IDLE));
    EXPECT_EQ(BEEPER_LAUNCH_MODE_ENABLED, lastBeeperMode);
    EXPECT_EQ(1080, rcCommand[THROTTLE]);
}

} // namespace
