/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * INAV is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with INAV.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 * Regression tests for fixed-wing auto-launch controller:
 * 1. FW_LAUNCH_STATE_FINISH pitch interpolation sign and unit consistency:
 *    - Centered pitch stick ramps smoothly from launch climb pitch to level.
 *    - Slight forward push (+rcCommand[PITCH] within deadband) ramps pitch DOWN
 *      toward pilot input, never UP toward stall.
 *    - Slight pull back (-rcCommand[PITCH] within deadband) ramps cleanly in
 *      signed RC command space with no negative-to-uint8 undefined behavior.
 * 2. Zero-duration MOTOR_SPINUP (launch_motor_spinup_time == 0) and FINISH
 *    (launch_end_time == 0) transition immediately without 0.0f / 0.0f = NaN.
 */

#include <cstdint>
#include <cstring>
#include <cmath>

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"

    #include "common/axis.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/rc_controls.h"
    #include "fc/runtime_config.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "io/beeper.h"
    #include "io/gps.h"
    #include "navigation/navigation.h"
    #define _Static_assert static_assert
    #include "navigation/navigation_private.h"
    #undef _Static_assert
    #include "sensors/battery.h"
    #include "sensors/gyro.h"

    navConfig_t navConfig_System = {};
    navConfig_t navConfig_Copy = {};

    static pidProfile_t pidProfileInstance = {};
    pidProfile_t *pidProfile_ProfileCurrent = &pidProfileInstance;

    static batteryProfile_t batteryProfileInstance = {};
    const batteryProfile_t *currentBatteryProfile = &batteryProfileInstance;

    int16_t rcCommand[4] = {};
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    navigationPosControl_t posControl = {};
    fpVector3_t imuMeasuredAccelBF = {};
    fpVector3_t imuMeasuredRotationBF = {};
    gpsSolutionData_t gpsSol = {};

    static bool stubThrottleLow = false;
    static bool stubFixedWingFlying = true;
    static float stubEstPosZ = 0.0f;
    static float stubTakeoffAlt = 0.0f;
    static int stubThrottleIdleValue = 1100;

    bool throttleStickIsLow(void)
    {
        return stubThrottleLow;
    }

    bool isRollPitchStickDeflected(uint8_t deadband)
    {
        return (ABS(rcCommand[ROLL]) > deadband) || (ABS(rcCommand[PITCH]) > deadband);
    }

    int getThrottleIdleValue(void)
    {
        return stubThrottleIdleValue;
    }

    uint16_t setDesiredThrottle(uint16_t throttle, bool allowMotorStop)
    {
        (void)allowMotorStop;
        return throttle;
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
        if (axis == Z) {
            return stubEstPosZ;
        }
        return 0.0f;
    }

    float getTakeoffAltitude(void)
    {
        return stubTakeoffAlt;
    }

    bool isFixedWingFlying(void)
    {
        return stubFixedWingFlying;
    }

    void pidResetErrorAccumulators(void)
    {
    }

    void pidResetTPAFilter(void)
    {
    }

    int16_t pidAngleToRcCommand(float angleDeciDegrees, int16_t maxInclination)
    {
        angleDeciDegrees = constrainf(angleDeciDegrees, (float)-maxInclination, (float)maxInclination);
        return scaleRangef(angleDeciDegrees, (float)-maxInclination, (float)maxInclination, -500.0f, 500.0f);
    }

    bool isGPSHeadingValid(void)
    {
        return false;
    }

    void beeper(beeperMode_e mode)
    {
        (void)mode;
    }
}

namespace {

constexpr uint8_t FW_LAUNCH_STATUS_MOTOR_DELAY = 6;
constexpr uint8_t FW_LAUNCH_STATUS_MOTOR_SPINUP = 7;
constexpr uint8_t FW_LAUNCH_STATUS_IN_PROGRESS = 8;
constexpr uint8_t FW_LAUNCH_STATUS_FINISH = 9;

class FwLaunchControllerTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&navConfig_System, 0, sizeof(navConfig_System));
        memset(&pidProfileInstance, 0, sizeof(pidProfileInstance));
        memset(&batteryProfileInstance, 0, sizeof(batteryProfileInstance));
        memset(&posControl, 0, sizeof(posControl));
        memset(&imuMeasuredAccelBF, 0, sizeof(imuMeasuredAccelBF));
        memset(&imuMeasuredRotationBF, 0, sizeof(imuMeasuredRotationBF));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(rcCommand, 0, sizeof(rcCommand));
        stateFlags = 0;
        flightModeFlags = 0;

        stubThrottleLow = false;
        stubFixedWingFlying = true;
        stubEstPosZ = 0.0f;
        stubTakeoffAlt = 0.0f;
        stubThrottleIdleValue = 1100;

        navConfig_System.fw.launch_motor_timer = 500;
        navConfig_System.fw.launch_motor_spinup_time = 100;
        navConfig_System.fw.launch_end_time = 3000;
        navConfig_System.fw.launch_min_time = 0;
        navConfig_System.fw.launch_timeout = 5000;
        navConfig_System.fw.launch_max_altitude = 0;
        navConfig_System.fw.launch_climb_angle = 18;
        navConfig_System.fw.launch_max_angle = 45;
        navConfig_System.fw.launch_manual_throttle = false;
        navConfig_System.fw.launch_land_abort_deadband = 100;

        batteryProfileInstance.nav.fw.launch_throttle = 1700;
        batteryProfileInstance.nav.fw.launch_idle_throttle = 1100;

        pidProfileInstance.max_angle_inclination[FD_PITCH] = 450; // 45 deg
    }

    // Drive the controller cleanly into FW_LAUNCH_STATE_FINISH starting at finishStartUs.
    void enterFinishState(timeUs_t finishStartUs, int16_t pilotPitch, int16_t pilotRoll, int16_t pilotThrottle)
    {
        const timeUs_t t0 = 1000000;
        resetFixedWingLaunchController(t0);
        // Move through WAIT_THROTTLE -> WAIT_DETECTION so pitchAngle is initialized to launch_climb_angle
        rcCommand[ROLL] = 0;
        rcCommand[PITCH] = 0;
        rcCommand[YAW] = 0;
        rcCommand[THROTTLE] = pilotThrottle;
        applyFixedWingLaunchController(t0);

        // Simulate detection handoff to MOTOR_DELAY -> MOTOR_SPINUP -> IN_PROGRESS -> FINISH
        const timeUs_t delayStart = t0 + MS2US(100);
        enableFixedWingLaunchController(delayStart);
        ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_DELAY);

        const timeUs_t spinupStart = delayStart + MS2US(navConfig_System.fw.launch_motor_timer + 1);
        rcCommand[ROLL] = 0;
        rcCommand[PITCH] = 0;
        rcCommand[YAW] = 0;
        rcCommand[THROTTLE] = pilotThrottle;
        applyFixedWingLaunchController(spinupStart);
        ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_SPINUP);

        const timeUs_t inProgressStart = spinupStart + MS2US(navConfig_System.fw.launch_motor_spinup_time);
        rcCommand[ROLL] = 0;
        rcCommand[PITCH] = 0;
        rcCommand[YAW] = 0;
        rcCommand[THROTTLE] = pilotThrottle;
        applyFixedWingLaunchController(inProgressStart);
        ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IN_PROGRESS);

        // Trigger transition to FINISH via timeout
        ASSERT_GE(finishStartUs, inProgressStart + MS2US(navConfig_System.fw.launch_timeout + 1));
        rcCommand[ROLL] = pilotRoll;
        rcCommand[PITCH] = pilotPitch;
        rcCommand[YAW] = 0;
        rcCommand[THROTTLE] = pilotThrottle;
        applyFixedWingLaunchController(finishStartUs);
    }
};

TEST_F(FwLaunchControllerTest, FinishCenteredStickRampsSmoothlyToLevel)
{
    const timeUs_t finishStartUs = 10000000;
    enterFinishState(finishStartUs, 0, 0, 1300);

    // At t=0 in FINISH: -200 (18 deg nose-up at 45 deg max inclination), throttle 1700
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
    EXPECT_EQ(rcCommand[PITCH], -200);
    EXPECT_EQ(rcCommand[ROLL], 0);
    EXPECT_EQ(rcCommand[YAW], 0);
    EXPECT_EQ(rcCommand[THROTTLE], 1700);

    // At 50% (1500 ms): halfway between -200 and 0 -> -100, throttle halfway 1700 -> 1300 = 1500
    rcCommand[ROLL] = 20;
    rcCommand[PITCH] = 0;
    rcCommand[YAW] = 30;
    rcCommand[THROTTLE] = 1300;
    applyFixedWingLaunchController(finishStartUs + MS2US(1500));
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
    EXPECT_EQ(rcCommand[PITCH], -100);
    EXPECT_EQ(rcCommand[ROLL], 0);
    EXPECT_EQ(rcCommand[YAW], 0);
    EXPECT_EQ(rcCommand[THROTTLE], 1500);

    // At 100% (3000 ms): exits to FW_LAUNCH_FLYING and preserves pilot RC
    rcCommand[ROLL] = 20;
    rcCommand[PITCH] = 0;
    rcCommand[YAW] = 30;
    rcCommand[THROTTLE] = 1300;
    applyFixedWingLaunchController(finishStartUs + MS2US(3000));
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[PITCH], 0);
    EXPECT_EQ(rcCommand[ROLL], 20);
    EXPECT_EQ(rcCommand[YAW], 30);
    EXPECT_EQ(rcCommand[THROTTLE], 1300);
}

TEST_F(FwLaunchControllerTest, FinishSlightPushForwardPitchesDownNeverUp)
{
    // Pilot pushes stick slightly forward (+80 <= deadband 100), requesting slight nose-DOWN.
    // Previously this ramped pitchAngle UP from 18 deg toward 80 deg -> commanded -500 (max nose-UP stall).
    const int16_t pilotPushForward = 80;
    const timeUs_t finishStartUs = 10000000;
    enterFinishState(finishStartUs, pilotPushForward, 0, 1400);

    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
    EXPECT_EQ(rcCommand[PITCH], -200);

    int16_t prevPitch = rcCommand[PITCH];
    for (timeMs_t ms = 300; ms < 3000; ms += 300) {
        rcCommand[ROLL] = 0;
        rcCommand[PITCH] = pilotPushForward;
        rcCommand[YAW] = 0;
        rcCommand[THROTTLE] = 1400;
        applyFixedWingLaunchController(finishStartUs + MS2US(ms));

        EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
        // Must monotonically pitch DOWN (more positive rcCommand[PITCH]), never pitch UP beyond -200
        EXPECT_GE(rcCommand[PITCH], prevPitch);
        EXPECT_GE(rcCommand[PITCH], -200);
        EXPECT_LE(rcCommand[PITCH], pilotPushForward);
        prevPitch = rcCommand[PITCH];
    }

    // Check midpoint specifically: halfway between -200 and +80 is -60
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = pilotPushForward;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1400;
    applyFixedWingLaunchController(finishStartUs + MS2US(1500));
    EXPECT_EQ(rcCommand[PITCH], -60);

    // At end of transition: reaches FW_LAUNCH_FLYING with pilot's +80 intact
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = pilotPushForward;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1400;
    applyFixedWingLaunchController(finishStartUs + MS2US(3000));
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[PITCH], pilotPushForward);
}

TEST_F(FwLaunchControllerTest, FinishSlightPullBackRampsCleanlyWithoutUnsignedWrap)
{
    // Use launch_climb_angle = 5 deg (-55 rcCommand) and pilot pull-back = -100 (within deadband 100).
    // Previously scaleRangef(1500, 0, 3000, 5, -100) = -47.5f assigned to uint8_t was C UB!
    navConfig_System.fw.launch_climb_angle = 5;
    const int16_t expectedLaunchPitchCmd = pidAngleToRcCommand(-DEGREES_TO_DECIDEGREES(5), 450);
    ASSERT_EQ(expectedLaunchPitchCmd, -55);

    const int16_t pilotPullBack = -100;
    const timeUs_t finishStartUs = 10000000;
    enterFinishState(finishStartUs, pilotPullBack, 0, 1500);

    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
    EXPECT_EQ(rcCommand[PITCH], expectedLaunchPitchCmd);

    // Midpoint between -55 and -100 is -77.5 -> lrintf rounds to -78
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = pilotPullBack;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1500;
    applyFixedWingLaunchController(finishStartUs + MS2US(1500));
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);
    EXPECT_EQ(rcCommand[PITCH], -78);

    // Completion hands off cleanly to pilot's -100
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = pilotPullBack;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1500;
    applyFixedWingLaunchController(finishStartUs + MS2US(3000));
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[PITCH], pilotPullBack);
}

TEST_F(FwLaunchControllerTest, ZeroSpinupTimeTransitionsImmediatelyWithoutNaN)
{
    navConfig_System.fw.launch_motor_spinup_time = 0;

    const timeUs_t t0 = 1000000;
    resetFixedWingLaunchController(t0);
    rcCommand[THROTTLE] = 1400;
    applyFixedWingLaunchController(t0);

    const timeUs_t delayStart = t0 + MS2US(100);
    enableFixedWingLaunchController(delayStart);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_DELAY);

    // First tick past MOTOR_DELAY enters MOTOR_SPINUP with elapsedTimeMs == 0 and motorSpinUpMs == 0.
    // Must complete MOTOR_SPINUP immediately without calling scaleRangef(0, 0, 0, ...) -> NaN.
    const timeUs_t spinupStart = delayStart + MS2US(navConfig_System.fw.launch_motor_timer + 1);
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = 0;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1400;
    applyFixedWingLaunchController(spinupStart);

    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IN_PROGRESS);
    EXPECT_EQ(rcCommand[THROTTLE], 1700);
    EXPECT_EQ(rcCommand[PITCH], -200);
}

TEST_F(FwLaunchControllerTest, ZeroEndTimeTransitionsImmediatelyWithoutNaN)
{
    navConfig_System.fw.launch_end_time = 0;
    navConfig_System.fw.launch_manual_throttle = true;

    const timeUs_t t0 = 1000000;
    resetFixedWingLaunchController(t0);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IN_PROGRESS);

    // Tick while launch is in progress
    rcCommand[ROLL] = 0;
    rcCommand[PITCH] = 0;
    rcCommand[YAW] = 0;
    rcCommand[THROTTLE] = 1450;
    applyFixedWingLaunchController(t0 + MS2US(1000));
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IN_PROGRESS);
    EXPECT_EQ(rcCommand[PITCH], -200);

    // Timeout triggers IN_PROGRESS -> FINISH with elapsedTimeMs == 0 and endTimeMs == 0.
    // Must transition straight to FW_LAUNCH_FLYING without 0/0 NaN and preserve pilot RC.
    rcCommand[ROLL] = 25;
    rcCommand[PITCH] = 40;
    rcCommand[YAW] = -15;
    rcCommand[THROTTLE] = 1450;
    applyFixedWingLaunchController(t0 + MS2US(navConfig_System.fw.launch_timeout + 1));

    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[ROLL], 25);
    EXPECT_EQ(rcCommand[PITCH], 40);
    EXPECT_EQ(rcCommand[YAW], -15);
    EXPECT_EQ(rcCommand[THROTTLE], 1450);
}

TEST_F(FwLaunchControllerTest, FinishStickDeflectedBeyondDeadbandExitsImmediately)
{
    const timeUs_t finishStartUs = 10000000;
    enterFinishState(finishStartUs, 0, 0, 1400);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_FINISH);

    // Deflecting pitch beyond deadband (100) must immediately exit FINISH -> FLYING
    // and leave pilot stick commands untouched.
    rcCommand[ROLL] = 35;
    rcCommand[PITCH] = 120;
    rcCommand[YAW] = -10;
    rcCommand[THROTTLE] = 1400;
    applyFixedWingLaunchController(finishStartUs + MS2US(500));

    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[ROLL], 35);
    EXPECT_EQ(rcCommand[PITCH], 120);
    EXPECT_EQ(rcCommand[YAW], -10);
    EXPECT_EQ(rcCommand[THROTTLE], 1400);
}

TEST_F(FwLaunchControllerTest, ZeroEndTimeAutoThrottleTransitionsImmediatelyWithoutNaN)
{
    navConfig_System.fw.launch_end_time = 0;
    navConfig_System.fw.launch_manual_throttle = false;

    const timeUs_t finishStartUs = 10000000;
    enterFinishState(finishStartUs, 30, 15, 1350);

    // IN_PROGRESS -> FINISH -> FLYING in a single tick without 0/0 NaN in throttle or pitch
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_FLYING);
    EXPECT_EQ(rcCommand[ROLL], 15);
    EXPECT_EQ(rcCommand[PITCH], 30);
    EXPECT_EQ(rcCommand[THROTTLE], 1700);
}

} // namespace
