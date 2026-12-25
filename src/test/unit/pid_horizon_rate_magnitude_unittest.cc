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

float calcHorizonRateMagnitude(void);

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

/* ---- Controllable stick deflection input ---- */
static int32_t fakeStickDeflection[3] = { 0, 0, 0 };

int32_t getRcStickDeflection(int32_t axis)
{
    if (axis >= 0 && axis < 3) {
        return fakeStickDeflection[axis];
    }
    return 0;
}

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

class PidHorizonRateMagnitudeTest : public ::testing::Test {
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
        batteryCfg.nav.fw.cruise_throttle = 1500;
        currentBatteryProfile = &batteryCfg;

        memset(&currentMixerConfig, 0, sizeof(currentMixerConfig));
        memset(&attitude, 0, sizeof(attitude));
        memset(&gyro, 0, sizeof(gyro));
        memset(rcCommand, 0, sizeof(rcCommand));
        rcCommand[THROTTLE] = 1500;
        fakeStickDeflection[FD_ROLL] = 0;
        fakeStickDeflection[FD_PITCH] = 0;
        fakeStickDeflection[FD_YAW] = 0;

        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;

        pidProfile_Storage[0] = pgResetTemplate_pidProfile;
        pidProfile_ProfileCurrent = &pidProfile_Storage[0];
    }

    void selectMultirotor()
    {
        currentMixerConfig.platformType = PLATFORM_MULTIROTOR;
        stateFlags = MULTIROTOR;
        pidInit();
        pidInitFilters();
    }

    void selectFixedWing()
    {
        currentMixerConfig.platformType = PLATFORM_AIRPLANE;
        stateFlags = AIRPLANE;
        pidInit();
        pidInitFilters();
    }
};

TEST_F(PidHorizonRateMagnitudeTest, McDLevelZeroCenteredStickReturnsOneNotNaN)
{
    selectMultirotor();
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].D = 0;
    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = 0;

    const float mag = calcHorizonRateMagnitude();
    EXPECT_TRUE(std::isfinite(mag));
    EXPECT_FLOAT_EQ(mag, 1.0f);
}

TEST_F(PidHorizonRateMagnitudeTest, McDLevelZeroDeflectedStickReturnsOne)
{
    selectMultirotor();
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].D = 0;

    fakeStickDeflection[FD_ROLL] = 250;
    fakeStickDeflection[FD_PITCH] = 0;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 1.0f);

    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = -500;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 1.0f);
}

TEST_F(PidHorizonRateMagnitudeTest, FwDLevelZeroCenteredAndDeflectedReturnOneNotNaN)
{
    selectFixedWing();
    pidProfileMutable()->bank_fw.pid[PID_LEVEL].D = 0;

    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = 0;
    const float centeredMag = calcHorizonRateMagnitude();
    EXPECT_TRUE(std::isfinite(centeredMag));
    EXPECT_FLOAT_EQ(centeredMag, 1.0f);

    fakeStickDeflection[FD_ROLL] = -100;
    fakeStickDeflection[FD_PITCH] = 50;
    const float deflectedMag = calcHorizonRateMagnitude();
    EXPECT_TRUE(std::isfinite(deflectedMag));
    EXPECT_FLOAT_EQ(deflectedMag, 1.0f);
}

TEST_F(PidHorizonRateMagnitudeTest, NonZeroDLevelInterpolatesAndClamps)
{
    selectMultirotor();
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].D = 75; /* modeTransitionStickPos = 0.75 */

    /* Centered -> 0.0 */
    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = 0;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 0.0f);

    /* Partial deflection: 150 / 500 = 0.30 -> 0.30 / 0.75 = 0.40 */
    fakeStickDeflection[FD_ROLL] = -150;
    fakeStickDeflection[FD_PITCH] = 50;
    EXPECT_NEAR(calcHorizonRateMagnitude(), 0.4f, 1e-6f);

    /* Exact transition point: 375 / 500 = 0.75 -> 1.0 */
    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = 375;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 1.0f);

    /* Beyond transition point -> clamped to 1.0 */
    fakeStickDeflection[FD_ROLL] = 500;
    fakeStickDeflection[FD_PITCH] = 0;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 1.0f);

    /* D > 100 clamps modeTransitionStickPos to 1.0 */
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].D = 150;
    fakeStickDeflection[FD_ROLL] = 250; /* 0.50 */
    fakeStickDeflection[FD_PITCH] = 0;
    EXPECT_FLOAT_EQ(calcHorizonRateMagnitude(), 0.5f);
}

TEST_F(PidHorizonRateMagnitudeTest, PidControllerInHorizonModeWithDLevelZeroStaysFinite)
{
    selectMultirotor();
    pidProfileMutable()->bank_mc.pid[PID_LEVEL].D = 0;
    armingFlags = ARMED;
    flightModeFlags = HORIZON_MODE;

    fakeStickDeflection[FD_ROLL] = 0;
    fakeStickDeflection[FD_PITCH] = 0;
    rcCommand[FD_ROLL] = 0;
    rcCommand[FD_PITCH] = 0;

    pidController(0.001f);

    EXPECT_TRUE(std::isfinite(axisPID_P[FD_ROLL]));
    EXPECT_TRUE(std::isfinite(axisPID_I[FD_ROLL]));
    EXPECT_TRUE(std::isfinite(axisPID_D[FD_ROLL]));
    EXPECT_TRUE(std::isfinite(axisPID_Setpoint[FD_ROLL]));
    EXPECT_TRUE(std::isfinite(axisPID_P[FD_PITCH]));
    EXPECT_TRUE(std::isfinite(axisPID_I[FD_PITCH]));
    EXPECT_TRUE(std::isfinite(axisPID_D[FD_PITCH]));
    EXPECT_TRUE(std::isfinite(axisPID_Setpoint[FD_PITCH]));
    EXPECT_TRUE(std::isfinite(getAxisIterm(FD_ROLL)));
    EXPECT_TRUE(std::isfinite(getAxisIterm(FD_PITCH)));
}
