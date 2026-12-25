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

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>
    #include <math.h>

    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/filter.h"
    #include "common/maths.h"
    #include "common/vector.h"
    #include "config/parameter_group.h"
    #include "fc/config.h"
    #include "fc/control_profile.h"
    #include "fc/fc_core.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_curves.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/pid.h"
    #include "navigation/navigation.h"
    #include "navigation/navigation_private.h"
    #include "sensors/acceleration.h"
    #include "sensors/battery.h"
    #include "sensors/gyro.h"
    #include "sensors/sensors.h"
}

static float g_lastClimbRate = 0.0f;
static float g_lastTargetAlt = 0.0f;
static climbRateToAltitudeControllerMode_e g_lastRocMode = ROC_TO_ALT_CURRENT;
static int g_updateClimbRateCalls = 0;

static int g_throttleIdle = 1100;
static uint16_t g_maxThrottle = 2000;

extern "C" {
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;
    int16_t rcCommand[4] = {};
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    acc_t acc = {};
    attitudeEulerAngles_t attitude = {};
    const batteryProfile_t *currentBatteryProfile = nullptr;
    failsafeConfig_t failsafeConfig_System = {};
    multicopterPosXyCoefficients_t multicopterPosXyCoefficients = {};
    navConfig_t navConfig_System = {};
    navSystemStatus_t NAV_Status = {};
    int16_t navDesiredVelocity[3] = {};
    navigationPosControl_t posControl = {};
    pidProfile_t *pidProfile_ProfileCurrent = nullptr;
    rcControlsConfig_t rcControlsConfig_System = {};

    int getThrottleIdleValue(void) { return g_throttleIdle; }
    uint16_t getMaxThrottle(void) { return g_maxThrottle; }

    void updateClimbRateToAltitudeController(float desiredClimbRate, float targetAltitude, climbRateToAltitudeControllerMode_e mode)
    {
        g_lastClimbRate = desiredClimbRate;
        g_lastTargetAlt = targetAltitude;
        g_lastRocMode = mode;
        g_updateClimbRateCalls++;
    }

    // Stubs for unrelated functions referenced by navigation_multicopter.c
    float averageAbsGyroRates(void) { return 0.0f; }
    float calculateCosTiltAngle(void) { return 1.0f; }
    void disarm(disarmReason_e) {}
    float getActiveSpeed(void) { return 0.0f; }
    float getDesiredClimbRate(float, timeDelta_t) { return 0.0f; }
    float getEstimatedActualVelocity(int) { return 0.0f; }
    motorStatus_e getMotorStatus(void) { return MOTOR_RUNNING; }
    bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
    bool isNavHoldPositionActive(void) { return false; }
    bool isRollPitchStickDeflected(uint8_t) { return false; }
    timeMs_t millis(void) { return 0; }
    const navEstimatedPosVel_t *navGetCurrentActualPositionAndVelocity(void) { return &posControl.actualState.abs; }
    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
    flightModeFlags_e navGetMappedFlightModes(navigationFSMState_t) { return (flightModeFlags_e)0; }
    bool navigationIsExecutingAnEmergencyLanding(void) { return false; }
    bool navigationIsFlyingAutonomousMode(void) { return false; }
    bool navigationRequiresAutoThrottleMode(void) { return false; }
    int16_t pidAngleToRcCommand(float, int16_t) { return 0; }
    bool sensors(uint32_t) { return false; }
    void setDesiredPosition(const fpVector3_t *, int32_t, navSetWaypointFlags_t) {}
    uint16_t setDesiredThrottle(uint16_t throttle, bool) { return throttle; }
    bool throttleStickIsLow(void) { return false; }
    void updateHeadingHoldTarget(int16_t) {}
}

class McSurfaceThrottleTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&posControl, 0, sizeof(posControl));
        memset(&navConfig_System, 0, sizeof(navConfig_System));
        memset(&rcControlsConfig_System, 0, sizeof(rcControlsConfig_System));
        memset(rcCommand, 0, sizeof(rcCommand));

        g_throttleIdle = 1100;
        g_maxThrottle = 2000;
        g_lastClimbRate = 0.0f;
        g_lastTargetAlt = 0.0f;
        g_lastRocMode = ROC_TO_ALT_CURRENT;
        g_updateClimbRateCalls = 0;

        navConfigMutable()->general.max_terrain_follow_altitude = 200;
        posControl.flags.isTerrainFollowEnabled = true;
        posControl.flags.estAglStatus = EST_NONE;
    }

    void configureThrMid(uint8_t thrMid)
    {
        controlConfig_t controlCfg;
        memset(&controlCfg, 0, sizeof(controlCfg));
        controlCfg.throttle.rcMid8 = thrMid;
        controlCfg.throttle.rcExpo8 = 0;
        generateThrottleCurve(&controlCfg);
    }
};

TEST_F(McSurfaceThrottleTest, ThrMidZeroUntrustedAglDoesNotDivideByZero)
{
    configureThrMid(0);
    ASSERT_EQ(g_throttleIdle, rcLookupThrottleMid());

    // Stick at idle -> max descent rate (-200 cm/s), no SIGFPE
    rcCommand[THROTTLE] = g_throttleIdle;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(1, g_updateClimbRateCalls);
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-200.0f, g_lastClimbRate);

    // Stick below idle -> clamped to max descent rate (-200 cm/s)
    rcCommand[THROTTLE] = g_throttleIdle - 50;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-200.0f, g_lastClimbRate);

    // Stick above idle (above throttleMid) -> min descent rate (-50 cm/s)
    rcCommand[THROTTLE] = g_throttleIdle + 200;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-50.0f, g_lastClimbRate);
}

TEST_F(McSurfaceThrottleTest, NormalThrMid50ScalesDescentRateLinearly)
{
    configureThrMid(50);
    const int16_t expectedMid = g_throttleIdle + (g_maxThrottle - g_throttleIdle) / 2;
    ASSERT_EQ(expectedMid, rcLookupThrottleMid());

    // Stick at idle -> -200 cm/s
    rcCommand[THROTTLE] = g_throttleIdle;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-200.0f, g_lastClimbRate);

    // Stick halfway between idle and mid -> -125 cm/s
    rcCommand[THROTTLE] = (g_throttleIdle + expectedMid) / 2;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-125.0f, g_lastClimbRate);

    // Stick at mid -> -50 cm/s
    rcCommand[THROTTLE] = expectedMid;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-50.0f, g_lastClimbRate);

    // Stick above mid -> clamped to -50 cm/s
    rcCommand[THROTTLE] = g_maxThrottle;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_EQ(ROC_TO_ALT_CONSTANT, g_lastRocMode);
    EXPECT_FLOAT_EQ(-50.0f, g_lastClimbRate);
}

TEST_F(McSurfaceThrottleTest, ThrMid100UntrustedAglRemainsBounded)
{
    configureThrMid(100);
    ASSERT_EQ(g_maxThrottle, rcLookupThrottleMid());

    rcCommand[THROTTLE] = g_throttleIdle;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_FLOAT_EQ(-200.0f, g_lastClimbRate);

    rcCommand[THROTTLE] = g_maxThrottle;
    EXPECT_TRUE(adjustMulticopterAltitudeFromRCInput());
    EXPECT_FLOAT_EQ(-50.0f, g_lastClimbRate);
}
