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

#include "gtest/gtest.h"

#include <cmath>

extern "C" {

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "build/debug.h"
#include "common/axis.h"
#include "common/filter.h"
#include "common/fp_pid.h"
#include "common/maths.h"
#include "common/vector.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"
#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/rc_controls.h"
#include "fc/rc_modes.h"
#include "fc/runtime_config.h"
#include "flight/adaptive_filter.h"
#include "flight/imu.h"
#include "flight/kalman.h"
#include "flight/mixer.h"
#include "flight/mixer_profile.h"
#include "flight/pid.h"
#include "flight/smith_predictor.h"
#include "navigation/navigation.h"
#include "programming/logic_condition.h"
#include "rx/rx.h"
#include "sensors/battery.h"
#include "sensors/gyro.h"
#include "sensors/pitotmeter.h"

/* Provided by pid_init_filters_all_axes_access.c */
void testPidResetState(void);
float testPidGetPtermLpfRC(int axis);
float testPidGetAngleFilterRC(int axis);
float testPidGetDBoostLpfRC(int axis);
float testPidGetDBoostLpfHz(void);
float testPidApplyPtermFilter(int axis, float input, float dT);
float testPidApplyAngleFilter(int axis, float input, float dT);

extern pidProfile_t pidProfile_Storage[];
extern const pidProfile_t pgResetTemplate_pidProfile;

/* ---- Globals referenced by flight/pid.c ---- */
uint32_t stateFlags = 0;
uint32_t flightModeFlags = 0;
uint32_t armingFlags = 0;
int16_t rcCommand[4] = { 0, 0, 0, 1500 };
int32_t debug[DEBUG32_VALUE_COUNT] = {};
uint8_t debugMode = 0;
attitudeEulerAngles_t attitude = {};
fpVector3_t HeadVecEFFiltered = {};
gyro_t gyro = {};
const controlConfig_t *currentControlProfile = nullptr;
const batteryProfile_t *currentBatteryProfile = nullptr;
mixerConfig_t currentMixerConfig = {};
bool isMixerTransitionMixing = false;
navConfig_t navConfig_System = {};
navConfig_t navConfig_Copy = {};

/* ---- Stubs for unrelated symbols referenced by flight/pid.c ---- */
float getAirspeedEstimate(void) { return 0.0f; }
bool pitotIsValidForAirspeed(bool) { return false; }
bool pitotIsHealthy(void) { return false; }
void adaptiveFilterPushRate(const flight_dynamics_index_t, const float, const uint8_t) {}
float applySmithPredictor(uint8_t, smithPredictor_t *, float sample) { return sample; }
void smithPredictorInit(smithPredictor_t *, float, float, uint16_t, uint32_t) {}
bool areSticksDeflected(void) { return false; }
void autotuneFixedWingUpdate(const flight_dynamics_index_t, float, float, float) {}
float calculateCosTiltAngle(void) { return 1.0f; }
rollPitchStatus_e calculateRollPitchCenterStatus(void) { return CENTERED; }
float getEstimatedActualVelocity(int) { return 0.0f; }
float getFlightAxisAngleOverride(uint8_t, float angle) { return angle; }
float getFlightAxisRateOverride(uint8_t, float rate) { return rate; }
bool isFlightAxisAngleOverrideActive(uint8_t) { return false; }
int16_t getRcCommandOverride(int16_t command[], uint8_t axis) { return command[axis]; }
uint32_t getLooptime(void) { return 1000; }
uint16_t getMaxThrottle(void) { return 2000; }
int getThrottleIdleValue(void) { return 1150; }
float getMotorMixRange(void) { return 0.0f; }
bool mixerIsOutputSaturated(void) { return false; }
int32_t getRcStickDeflection(int32_t) { return 0; }
void gyroKalmanUpdateSetpoint(uint8_t, float) {}
void imuTransformVectorEarthToBody(fpVector3_t *) {}
bool isAdjustingPosition(void) { return false; }
bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
bool isFwAutoModeActive(boxId_e) { return false; }
timeMs_t millis(void) { return 0; }
int8_t navCheckActiveAngleHoldAxis(void) { return 0; }
int8_t navigationGetHeadingControlState(void) { return 0; }
bool navigationIsControllingAltitude(void) { return false; }
bool navigationIsControllingThrottle(void) { return false; }
float navPidApply3(pidController_t *, const float, const float, const float, const float, const float, const pidControllerFlags_e, const float, const float) { return 0.0f; }
void navPidInit(pidController_t *, float, float, float, float, float, float) {}
void navPidReset(pidController_t *) {}
int16_t rxGetChannelValue(unsigned) { return 1500; }
bool sensors(uint32_t) { return false; }

} /* extern "C" */

namespace {

float expectedPt1RC(float cutoffHz)
{
    return 1.0f / (2.0f * M_PIf * cutoffHz);
}

class PidInitFiltersAllAxesTest : public ::testing::Test {
protected:
    controlConfig_t controlCfg;
    batteryProfile_t batteryCfg;

    void SetUp() override
    {
        memset(&controlCfg, 0, sizeof(controlCfg));
        controlCfg.stabilized.rates[FD_ROLL] = 40;
        controlCfg.stabilized.rates[FD_PITCH] = 40;
        controlCfg.stabilized.rates[FD_YAW] = 40;
        currentControlProfile = &controlCfg;

        memset(&batteryCfg, 0, sizeof(batteryCfg));
        currentBatteryProfile = &batteryCfg;

        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        currentMixerConfig.platformType = PLATFORM_MULTIROTOR;
        stateFlags = MULTIROTOR;
        flightModeFlags = 0;
        armingFlags = 0;

        pidProfile_Storage[0] = pgResetTemplate_pidProfile;
        pidProfile_ProfileCurrent = &pidProfile_Storage[0];

        testPidResetState();
    }
};

TEST_F(PidInitFiltersAllAxesTest, InitializesAngleAndDBoostFiltersOnAllAxesAndYawPtermLpf)
{
    pidProfileMutable()->yaw_lpf_hz = 30;
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].I = 15;

    pidInit();
    ASSERT_TRUE(pidInitFilters());

    const float expectedAngleRC = expectedPt1RC(15.0f);
    const float expectedDBoostRC = expectedPt1RC(testPidGetDBoostLpfHz());
    const float expectedYawLpfRC = expectedPt1RC(30.0f);

    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_TRUE(std::isfinite(testPidGetAngleFilterRC(axis)));
        EXPECT_NEAR(testPidGetAngleFilterRC(axis), expectedAngleRC, 1e-6f) << "axis=" << axis;

        EXPECT_TRUE(std::isfinite(testPidGetDBoostLpfRC(axis)));
        EXPECT_NEAR(testPidGetDBoostLpfRC(axis), expectedDBoostRC, 1e-6f) << "axis=" << axis;
    }

    EXPECT_TRUE(std::isfinite(testPidGetPtermLpfRC(FD_YAW)));
    EXPECT_NEAR(testPidGetPtermLpfRC(FD_YAW), expectedYawLpfRC, 1e-6f);

    /* Yaw P-term filter must actually attenuate a step (not pass-through at RC == 0) */
    const float yawFiltered = testPidApplyPtermFilter(FD_YAW, 100.0f, 0.001f);
    EXPECT_GT(yawFiltered, 0.0f);
    EXPECT_LT(yawFiltered, 25.0f);

    /* Roll and pitch P-term filter remains pass-through */
    EXPECT_FLOAT_EQ(testPidApplyPtermFilter(FD_ROLL, 100.0f, 0.001f), 100.0f);
    EXPECT_FLOAT_EQ(testPidApplyPtermFilter(FD_PITCH, 100.0f, 0.001f), 100.0f);
}

TEST_F(PidInitFiltersAllAxesTest, PitchAngleFilterAttenuatesIdenticallyToRoll)
{
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].I = 10;

    pidInit();
    ASSERT_TRUE(pidInitFilters());

    const float rollStep = testPidApplyAngleFilter(FD_ROLL, 100.0f, 0.001f);
    const float pitchStep = testPidApplyAngleFilter(FD_PITCH, 100.0f, 0.001f);

    EXPECT_GT(pitchStep, 0.0f);
    EXPECT_LT(pitchStep, 20.0f);
    EXPECT_FLOAT_EQ(pitchStep, rollStep);
}

TEST_F(PidInitFiltersAllAxesTest, StandalonePidInitFiltersUpdatesYawLpfHzAndHandlesZero)
{
    pidProfileMutable()->yaw_lpf_hz = 30;
    pidInit();
    ASSERT_TRUE(pidInitFilters());
    EXPECT_NEAR(testPidGetPtermLpfRC(FD_YAW), expectedPt1RC(30.0f), 1e-6f);

    /* Simulates MSP_SET_FILTER_CONFIG calling pidInitFilters() without pidInit() */
    pidProfileMutable()->yaw_lpf_hz = 15;
    ASSERT_TRUE(pidInitFilters());
    EXPECT_NEAR(testPidGetPtermLpfRC(FD_YAW), expectedPt1RC(15.0f), 1e-6f);

    /* Setting yaw_lpf_hz = 0 disables yaw P-term filtering without +Inf/NaN */
    pidProfileMutable()->yaw_lpf_hz = 0;
    ASSERT_TRUE(pidInitFilters());
    EXPECT_FLOAT_EQ(testPidApplyPtermFilter(FD_YAW, 100.0f, 0.001f), 100.0f);
    EXPECT_TRUE(std::isfinite(testPidGetPtermLpfRC(FD_YAW)));
}

TEST_F(PidInitFiltersAllAxesTest, ZeroLevelIDoesNotProduceInfOrNaN)
{
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].I = 0;

    pidInit();
    ASSERT_TRUE(pidInitFilters());

    const float expectedDBoostRC = expectedPt1RC(testPidGetDBoostLpfHz());
    for (int axis = FD_ROLL; axis <= FD_YAW; axis++) {
        EXPECT_TRUE(std::isfinite(testPidGetAngleFilterRC(axis)));
        EXPECT_FLOAT_EQ(testPidGetAngleFilterRC(axis), 0.0f);
        EXPECT_NEAR(testPidGetDBoostLpfRC(axis), expectedDBoostRC, 1e-6f);
    }
}

} // namespace
