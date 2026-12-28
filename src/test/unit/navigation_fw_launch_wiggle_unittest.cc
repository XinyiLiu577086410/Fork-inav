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
 * Regression tests for fixed-wing autolaunch wiggle-to-wake-idle detection:
 * 1. gyroRateDps(YAW) already returns deg/s — must NOT be scaled by (4 / 16.4),
 *    which previously raised the real threshold from 50/40 dps to >205/164 dps.
 * 2. Wiggle state (wiggleCount / wiggleStageOne) must reset after triggering,
 *    on throttle-low cancel, on controller reset, and on abort so a subsequent
 *    wiggle within 500 ms still triggers cleanly.
 * 3. Tilt-angle guard (launch_max_angle) and 32-bit microsecond wraparound
 *    timeout handling.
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

    bool hasIdleWakeWiggleSucceeded(timeUs_t currentTimeUs);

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
    static float stubCosTiltAngle = 1.0f;
    static int16_t stubYawRateDps = 0;
    static int stubThrottleIdleValue = 1080;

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
        return stubCosTiltAngle;
    }

    int16_t gyroRateDps(int axis)
    {
        return (axis == YAW) ? stubYawRateDps : 0;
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

constexpr uint8_t FW_LAUNCH_STATUS_WAIT_THROTTLE = 0;
constexpr uint8_t FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT = 1;
constexpr uint8_t FW_LAUNCH_STATUS_MOTOR_IDLE = 3;

class FwLaunchWiggleWakeTest : public ::testing::Test {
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
        stubCosTiltAngle = 1.0f;
        stubYawRateDps = 0;
        stubThrottleIdleValue = 1080;

        navConfig_System.fw.launch_max_angle = 45;
        navConfig_System.fw.launch_wiggle_wake_idle = 1;
        navConfig_System.fw.launch_idle_motor_timer = 0;
        navConfig_System.fw.launch_climb_angle = 18;
        pidProfileInstance.max_angle_inclination[FD_PITCH] = 450;
        batteryProfileInstance.nav.fw.launch_idle_throttle = 1150;

        resetFixedWingLaunchController(1000000);
    }
};

TEST_F(FwLaunchWiggleWakeTest, SingleWiggleTriggersAtIntended50DpsThreshold)
{
    // Enter IDLE_WIGGLE_WAIT
    applyFixedWingLaunchController(1000000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // Gentle movement below 50 dps must NOT trigger
    stubYawRateDps = 35;
    applyFixedWingLaunchController(1020000);
    stubYawRateDps = -35;
    applyFixedWingLaunchController(1060000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // Realistic 60 dps left-right yaw wiggle (previously failed because 60 * 4 / 16.4 = 14 <= 50)
    stubYawRateDps = 60;
    applyFixedWingLaunchController(1100000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    stubYawRateDps = -60;
    applyFixedWingLaunchController(1160000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_IDLE);
}

TEST_F(FwLaunchWiggleWakeTest, DoubleWiggleTriggersAtIntended40DpsThreshold)
{
    navConfig_System.fw.launch_wiggle_wake_idle = 2;
    resetFixedWingLaunchController(1000000);
    applyFixedWingLaunchController(1000000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // First wiggle at 45 dps (> 40 dps threshold for 2-wiggle mode)
    stubYawRateDps = 45;
    applyFixedWingLaunchController(1050000);
    stubYawRateDps = -45;
    applyFixedWingLaunchController(1100000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // Second wiggle within 500 ms completes wake
    stubYawRateDps = 45;
    applyFixedWingLaunchController(1250000);
    stubYawRateDps = -45;
    applyFixedWingLaunchController(1300000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_IDLE);
}

TEST_F(FwLaunchWiggleWakeTest, ResetsStateOnTriggerAndThrottleCancelWithin500Ms)
{
    // First wiggle triggers MOTOR_IDLE
    applyFixedWingLaunchController(2000000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    stubYawRateDps = 70;
    applyFixedWingLaunchController(2020000);
    stubYawRateDps = -70;
    applyFixedWingLaunchController(2060000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_IDLE);

    // Pilot lowers throttle within 100 ms to cancel, then raises throttle again within 200 ms
    stubYawRateDps = 0;
    stubThrottleLow = true;
    applyFixedWingLaunchController(2100000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_WAIT_THROTTLE);

    stubThrottleLow = false;
    applyFixedWingLaunchController(2150000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // A fresh single wiggle must still wake idle immediately (previously stale wiggleCount == 1 became 2 != 1)
    stubYawRateDps = 70;
    applyFixedWingLaunchController(2180000);
    stubYawRateDps = -70;
    applyFixedWingLaunchController(2220000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_MOTOR_IDLE);
}

TEST_F(FwLaunchWiggleWakeTest, RespectsMaxTiltAngleGuard)
{
    applyFixedWingLaunchController(3000000);
    ASSERT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);

    // Tilted 60 deg (> launch_max_angle = 45 deg) -> cos(60) = 0.5 < cos(45) = 0.707
    stubCosTiltAngle = 0.5f;
    stubYawRateDps = 100;
    applyFixedWingLaunchController(3020000);
    stubYawRateDps = -100;
    applyFixedWingLaunchController(3060000);
    EXPECT_EQ(fixedWingLaunchStatus(), FW_LAUNCH_STATUS_IDLE_WIGGLE_WAIT);
}

TEST_F(FwLaunchWiggleWakeTest, StageTimeoutAnd32BitMicrosWraparound)
{
    // Stage 1 just before uint32_t micros() wraparound
    const timeUs_t t1 = UINT32_MAX - MS2US(40);
    stubYawRateDps = 80;
    EXPECT_FALSE(hasIdleWakeWiggleSucceeded(t1));

    // Reversal 70 ms later (wraps past 0, still within 100 ms window) -> must trigger
    const timeUs_t t2 = t1 + MS2US(70);
    stubYawRateDps = -80;
    EXPECT_TRUE(hasIdleWakeWiggleSucceeded(t2));

    // Stage 1 followed by >100 ms gap must expire and not trigger
    const timeUs_t t3 = t2 + MS2US(100);
    stubYawRateDps = 80;
    EXPECT_FALSE(hasIdleWakeWiggleSucceeded(t3));

    const timeUs_t t4 = t3 + MS2US(150);
    stubYawRateDps = -80;
    EXPECT_FALSE(hasIdleWakeWiggleSucceeded(t4));
}

} // namespace
