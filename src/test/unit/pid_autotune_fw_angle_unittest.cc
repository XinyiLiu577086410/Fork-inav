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

#include <cmath>

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "blackbox/blackbox.h"
    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/fp_pid.h"
    #include "common/maths.h"
    #include "common/utils.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "drivers/time.h"
    #include "fc/control_profile.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/pid.h"

    // Globals normally defined in other translation units
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    const controlConfig_t *currentControlProfile = nullptr;

    pidProfile_t pidProfile_Storage[1];
    pidProfile_t *pidProfile_ProfileCurrent = &pidProfile_Storage[0];

    static timeMs_t g_nowMs = 1000;
    static pidBank_t g_pidBank = {};

    timeMs_t millis(void)
    {
        return g_nowMs;
    }

    const pidBank_t *pidBank(void)
    {
        return &g_pidBank;
    }

    pidBank_t *pidBankMutable(void)
    {
        return &g_pidBank;
    }

    uint16_t getPidSumLimit(const flight_dynamics_index_t axis)
    {
        UNUSED(axis);
        return 500;
    }

    void schedulePidGainsUpdate(void) {}

    bool isFwAutoModeActive(boxId_e modeId)
    {
        UNUSED(modeId);
        return false;
    }

    bool feature(uint32_t mask)
    {
        UNUSED(mask);
        return false;
    }

    void blackboxLogEvent(FlightLogEvent event, flightLogEventData_t *data)
    {
        UNUSED(event);
        UNUSED(data);
    }

    // Defined by PG_REGISTER_WITH_RESET_TEMPLATE in flight/pid_autotune.c
    extern pidAutotuneConfig_t pidAutotuneConfig_System;
    extern const pidAutotuneConfig_t pgResetTemplate_pidAutotuneConfig;

    // Provided by pid_autotune_fw_angle_access.c
    void autotuneStart(void);
    uint32_t testAutotuneGetUpdateCount(flight_dynamics_index_t axis);
    float testAutotuneGetAbsDesiredRateAccum(flight_dynamics_index_t axis);
    float testAutotuneGetAbsReachedRateAccum(flight_dynamics_index_t axis);
    float testAutotuneGetAbsPidOutputAccum(flight_dynamics_index_t axis);
}

namespace {

class PidAutotuneFwAngleTest : public ::testing::Test {
protected:
    controlConfig_t controlCfg;

    void SetUp() override
    {
        memset(&controlCfg, 0, sizeof(controlCfg));
        memset(&pidProfile_Storage[0], 0, sizeof(pidProfile_Storage[0]));
        memset(&g_pidBank, 0, sizeof(g_pidBank));

        pidProfile_ProfileCurrent = &pidProfile_Storage[0];
        pidAutotuneConfig_System = pgResetTemplate_pidAutotuneConfig;
        pidAutotuneConfig_System.fw_min_stick = 50;

        controlCfg.stabilized.rates[FD_ROLL] = 20;   // 200 deg/s
        controlCfg.stabilized.rates[FD_PITCH] = 20;  // 200 deg/s
        controlCfg.stabilized.rates[FD_YAW] = 10;    // 100 deg/s
        currentControlProfile = &controlCfg;

        g_pidBank.pid[PID_ROLL].FF = 50;
        g_pidBank.pid[PID_PITCH].FF = 50;
        g_pidBank.pid[PID_YAW].FF = 50;
        g_pidBank.pid[PID_LEVEL].P = 20;             // 20 / 6.56 ~= 3.049 (deg/s)/deg

        pidProfile_Storage[0].max_angle_inclination[AI_ROLL] = 300;   // 30 deg -> ~91.46 deg/s
        pidProfile_Storage[0].max_angle_inclination[AI_PITCH] = 250;  // 25 deg -> ~76.22 deg/s
        pidProfile_Storage[0].pidItermLimitPercent = 33;

        flightModeFlags = 0;
        stateFlags = 0;
        armingFlags = 0;

        // Advance well past any previous sample timestamp from prior tests
        g_nowMs += 1000;
        autotuneStart();
    }

    void stepAutotune(flight_dynamics_index_t axis, float desiredRate, float reachedRate, float pidOutput)
    {
        g_nowMs += 25;
        autotuneFixedWingUpdate(axis, desiredRate, reachedRate, pidOutput);
    }
};

TEST_F(PidAutotuneFwAngleTest, YawInAngleModeWithZeroItermLimitDoesNotReadOobOrDivideByZero)
{
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    pidProfile_Storage[0].pidItermLimitPercent = 0;

    // 40 deg/s is 40% of 100 deg/s yaw rate (< 50% fw_min_stick), so no sample should be recorded.
    // Before the fix, max_angle_inclination[FD_YAW] read pidItermLimitPercent (0), producing
    // an OOB read and float division by zero (40 / 0 = +Inf > 0.5).
    stepAutotune(FD_YAW, 40.0f, 40.0f, 200.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_YAW), 0u);

    // 60 deg/s is 60% of 100 deg/s yaw rate (> 50% fw_min_stick), so sample should be recorded cleanly.
    stepAutotune(FD_YAW, 60.0f, 55.0f, 250.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_YAW), 1u);
    EXPECT_TRUE(std::isfinite(testAutotuneGetAbsDesiredRateAccum(FD_YAW)));
    EXPECT_TRUE(std::isfinite(testAutotuneGetAbsReachedRateAccum(FD_YAW)));
    EXPECT_TRUE(std::isfinite(testAutotuneGetAbsPidOutputAccum(FD_YAW)));
    EXPECT_FLOAT_EQ(testAutotuneGetAbsDesiredRateAccum(FD_YAW), 60.0f);
    EXPECT_FLOAT_EQ(testAutotuneGetAbsReachedRateAccum(FD_YAW), 55.0f);
    EXPECT_FLOAT_EQ(testAutotuneGetAbsPidOutputAccum(FD_YAW), 250.0f);
}

TEST_F(PidAutotuneFwAngleTest, YawInAngleModeIgnoresItermLimitPercentNeighborField)
{
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    pidProfile_Storage[0].pidItermLimitPercent = 33;

    // Before the fix, reading max_angle_inclination[FD_YAW] interpreted pidItermLimitPercent=33
    // as 3.3 deg -> maxDesiredRateInAngleMode ~= 10.06 deg/s, causing 40 deg/s to falsely exceed
    // fw_min_stick (40 / 10.06 > 0.5). With the fix, yaw stays rate-controlled at 100 deg/s.
    stepAutotune(FD_YAW, 40.0f, 40.0f, 180.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_YAW), 0u);

    stepAutotune(FD_YAW, 65.0f, 60.0f, 240.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_YAW), 1u);
    EXPECT_FLOAT_EQ(testAutotuneGetAbsDesiredRateAccum(FD_YAW), 65.0f);
}

TEST_F(PidAutotuneFwAngleTest, RollAndPitchInAngleModeStillCappedByMaxAngleInclination)
{
    ENABLE_FLIGHT_MODE(ANGLE_MODE);

    // Roll max angle 30 deg * (20 / 6.56) ~= 91.46 deg/s (< 200 deg/s rate setting).
    // 50% threshold is ~45.73 deg/s (vs 100 deg/s uncapped).
    stepAutotune(FD_ROLL, 40.0f, 40.0f, 100.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_ROLL), 0u);

    stepAutotune(FD_ROLL, 55.0f, 52.0f, 160.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_ROLL), 1u);
    EXPECT_FLOAT_EQ(testAutotuneGetAbsDesiredRateAccum(FD_ROLL), 55.0f);

    // Pitch max angle 25 deg * (20 / 6.56) ~= 76.22 deg/s (< 200 deg/s rate setting).
    // 50% threshold is ~38.11 deg/s (vs 100 deg/s uncapped).
    stepAutotune(FD_PITCH, 30.0f, 30.0f, 90.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_PITCH), 0u);

    stepAutotune(FD_PITCH, 45.0f, 42.0f, 130.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_PITCH), 1u);
    EXPECT_FLOAT_EQ(testAutotuneGetAbsDesiredRateAccum(FD_PITCH), 45.0f);
}

TEST_F(PidAutotuneFwAngleTest, ZeroMaxDesiredRateDoesNotDivideByZero)
{
    // Zero roll inclination in ANGLE_MODE -> maxDesiredRate == 0
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    pidProfile_Storage[0].max_angle_inclination[AI_ROLL] = 0;

    stepAutotune(FD_ROLL, 50.0f, 50.0f, 100.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_ROLL), 0u);
    EXPECT_TRUE(std::isfinite(testAutotuneGetAbsDesiredRateAccum(FD_ROLL)));

    // Zero yaw rate setting -> maxDesiredRate == 0
    DISABLE_FLIGHT_MODE(ANGLE_MODE);
    controlCfg.stabilized.rates[FD_YAW] = 0;
    autotuneStart();

    stepAutotune(FD_YAW, 50.0f, 50.0f, 100.0f);
    EXPECT_EQ(testAutotuneGetUpdateCount(FD_YAW), 0u);
    EXPECT_TRUE(std::isfinite(testAutotuneGetAbsDesiredRateAccum(FD_YAW)));
}

} // namespace
