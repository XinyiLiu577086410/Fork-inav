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

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

extern "C" {
#include "platform.h"

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_io.h"
#include "build/debug.h"
#include "common/axis.h"
#include "common/time.h"
#include "common/utils.h"
#include "config/feature.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"
#include "drivers/pwm_output.h"
#include "drivers/serial.h"
#include "drivers/system.h"
#include "fc/cli.h"
#include "fc/config.h"
#include "fc/control_profile.h"
#include "fc/fc_core.h"
#include "fc/rc_adjustments.h"
#include "fc/rc_controls.h"
#include "fc/rc_curves.h"
#include "fc/rc_modes.h"
#include "fc/rc_smoothing.h"
#include "fc/runtime_config.h"
#include "fc/stats.h"
#include "flight/failsafe.h"
#include "flight/imu.h"
#include "flight/mixer.h"
#include "flight/mixer_profile.h"
#include "flight/pid.h"
#include "flight/power_limits.h"
#include "flight/rate_dynamics.h"
#include "flight/servos.h"
#include "io/beeper.h"
#include "io/gps.h"
#include "io/serial.h"
#include "io/statusindicator.h"
#include "msp/msp_serial.h"
#include "navigation/navigation.h"
#include "programming/logic_condition.h"
#include "programming/pid.h"
#include "rx/rx.h"
#include "scheduler/scheduler.h"
#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/diagnostics.h"
#include "sensors/gyro.h"
#include "sensors/opflow.h"
#include "sensors/pitotmeter.h"
#include "sensors/sensors.h"
#include "telemetry/telemetry.h"

void testUpdateArmingStatus(void);
bool lockMainPID(void);

// Controllable test state
static bool fakeThrottleLow = true;
static bool fakeMotorstopEnabled = false;

// PG storage needed by fc_core.c
armingConfig_t armingConfig_System = {};
armingConfig_t armingConfig_Copy = {};
systemConfig_t systemConfig_System = {};
systemConfig_t systemConfig_Copy = {};
failsafeConfig_t failsafeConfig_System = {};
failsafeConfig_t failsafeConfig_Copy = {};
rxConfig_t rxConfig_System = {};
rxConfig_t rxConfig_Copy = {};
rcControlsConfig_t rcControlsConfig_System = {};
rcControlsConfig_t rcControlsConfig_Copy = {};
motorConfig_t motorConfig_System = {};
motorConfig_t motorConfig_Copy = {};
navConfig_t navConfig_System = {};
navConfig_t navConfig_Copy = {};
pidProfile_t pidProfile_System = {};
pidProfile_t pidProfile_Copy = {};
gyroConfig_t gyroConfig_System = {};
gyroConfig_t gyroConfig_Copy = {};
accelerometerConfig_t accelerometerConfig_System = {};
accelerometerConfig_t accelerometerConfig_Copy = {};
mixerProfile_t mixerProfiles_SystemArray[MAX_MIXER_PROFILE_COUNT] = {};
mixerProfile_t mixerProfiles_CopyArray[MAX_MIXER_PROFILE_COUNT] = {};
controlConfig_t controlConfig_System = {};
controlConfig_t controlConfig_Copy = {};
imuConfig_t imuConfig_System = {};
imuConfig_t imuConfig_Copy = {};
blackboxConfig_t blackboxConfig_System = {};
blackboxConfig_t blackboxConfig_Copy = {};
telemetryConfig_t telemetryConfig_System = {};
telemetryConfig_t telemetryConfig_Copy = {};

// Runtime globals
uint32_t armingFlags = 0;
uint32_t stateFlags = 0;
uint32_t flightModeFlags = 0;
int16_t rcCommand[4] = {};
int16_t rcData[MAX_SUPPORTED_RC_CHANNEL_COUNT] = {};
bool cliMode = false;
bool cmsInMenu = false;
int32_t debug[DEBUG32_VALUE_COUNT] = {};
uint8_t debugMode = 0;
mixerConfig_t currentMixerConfig = {};
int currentMixerProfileIndex = 0;
bool isMixerTransitionMixing = false;
attitudeEulerAngles_t attitude = {};
gyro_t gyro = {};
acc_t acc = {};
rxRuntimeConfig_t rxRuntimeConfig = {};
gpsSolutionData_t gpsSol = {};
simulatorData_t simulatorData = {};
uint16_t averageSystemLoadPercent = 0;
const controlConfig_t *currentControlProfile = &controlConfig_System;
uint64_t logicConditionsGlobalFlags = 0;

// Controllable stubs exercised by updateArmingStatus()
bool throttleStickIsLow(void) { return fakeThrottleLow; }
bool ifMotorstopFeatureEnabled(void) { return fakeMotorstopEnabled; }
bool failsafeIsReceivingRxData(void) { return true; }
navArmingBlocker_e navigationIsBlockingArming(bool *usedBypass) { UNUSED(usedBypass); return NAV_ARMING_BLOCKER_NONE; }
bool isNavLaunchEnabled(void) { return false; }
bool isRollPitchStickDeflected(uint8_t deadband) { UNUSED(deadband); return false; }
bool sensors(uint32_t mask) { UNUSED(mask); return false; }
bool feature(uint32_t mask) { UNUSED(mask); return false; }
bool isAccRequired(void) { return false; }
bool isHardwareHealthy(void) { return true; }
bool IS_RC_MODE_ACTIVE(boxId_e boxId) { UNUSED(boxId); return false; }
bool isModeActivationConditionPresent(boxId_e boxId) { UNUSED(boxId); return false; }
void beeper(beeperMode_e mode) { UNUSED(mode); }
void warningLedFlash(void) {}
void warningLedDisable(void) {}
void warningLedUpdate(void) {}
bool accIsCalibrationComplete(void) { return true; }
bool gyroIsCalibrationComplete(void) { return true; }
bool baroIsCalibrationComplete(void) { return true; }
bool compassIsCalibrationComplete(void) { return true; }
bool navIsCalibrationComplete(void) { return true; }
bool pitotIsCalibrationComplete(void) { return true; }
timeMs_t millis(void) { return 10000; }
timeUs_t micros(void) { return 10000000; }

// Minimal link stubs for remaining functions in fc_core.c
int applyRateDynamics(int rcCmd, const int axis, const float dT) { UNUSED(axis); UNUSED(dT); return rcCmd; }
void applyWaypointNavigationAndAltitudeHold(void) {}
void autotuneUpdateState(void) {}
void beeperConfirmationBeeps(uint8_t beepCount) { UNUSED(beepCount); }
void beeperSilence(void) {}
void blackboxFinish(void) {}
void blackboxStart(void) {}
void blackboxUpdate(timeUs_t currentTimeUs) { UNUSED(currentTimeUs); }
float calculateCosTiltAngle(void) { return 1.0f; }
rollPitchStatus_e calculateRollPitchCenterStatus(void) { return CENTERED; }
bool calculateRxChannelsAndUpdateFailsafe(timeUs_t currentTimeUs) { UNUSED(currentTimeUs); return false; }
void delay(uint32_t ms) { UNUSED(ms); }
void failsafeApplyControlInput(void) {}
bool failsafeIsMonitoring(void) { return false; }
bool failsafeRequiresAngleMode(void) { return false; }
bool failsafeShouldApplyControlInput(void) { return false; }
void failsafeStartMonitoring(void) {}
void failsafeUpdateRcCommandValues(void) {}
void failsafeUpdateState(void) {}
serialPort_t *findNextSharedSerialPort(uint32_t functionMask, serialPortFunction_e sharedWithFunction) { UNUSED(functionMask); UNUSED(sharedWithFunction); return NULL; }
serialPort_t *findSharedSerialPort(uint32_t functionMask, serialPortFunction_e sharedWithFunction) { UNUSED(functionMask); UNUSED(sharedWithFunction); return NULL; }
uint8_t fixedWingLaunchStatus(void) { return 0; }
BlackboxState getBlackboxState(void) { return BLACKBOX_STATE_DISABLED; }
float getEstimatedActualVelocity(int axis) { UNUSED(axis); return 0.0f; }
timeDelta_t getTaskDeltaTime(cfTaskId_e taskId) { UNUSED(taskId); return 0; }
int getThrottleIdleValue(void) { return 1000; }
void gyroFilter(void) {}
void gyroUpdate(void) {}
void imuUpdateAccelerometer(void) {}
void imuUpdateAttitude(timeUs_t currentTimeUs) { UNUSED(currentTimeUs); }
bool isBlackboxDeviceFull(void) { return false; }
bool isMixerUsingServos(void) { return false; }
bool isProbablyStillFlying(void) { return false; }
bool isServoOutputEnabled(void) { return false; }
bool lockMainPID(void) { return false; }
void logicConditionReset(void) {}
void mixTable(float dT) { UNUSED(dT); }
void mspSerialAllocatePorts(void) {}
void mspSerialReleasePortIfAllocated(struct serialPort_s *serialPort) { UNUSED(serialPort); }
bool navigationPositionEstimateIsHealthy(void) { return true; }
bool navigationRequiresAngleMode(void) { return false; }
bool navigationRequiresThrottleTiltCompensation(void) { return false; }
bool navigationRequiresTurnAssistance(void) { return false; }
void opflowGyroUpdateCallback(timeUs_t currentTimeUs) { UNUSED(currentTimeUs); }
void pidController(float dT) { UNUSED(dT); }
void pidResetErrorAccumulators(void) {}
void powerLimiterApply(int16_t *throttleCommand) { UNUSED(throttleCommand); }
void processAirmode(void) {}
void processDelayedSave(void) {}
void processRcAdjustments(struct controlConfig_s *controlConfig, bool canUseRxData) { UNUSED(controlConfig); UNUSED(canUseRxData); }
void processRcStickPositions(bool isThrottleLow) { UNUSED(isThrottleLow); }
void processServoAutotrim(const float dT) { UNUSED(dT); }
void programmingPidReset(void) {}
void rcInterpolationApply(bool isRXDataNew, timeUs_t currentTimeUs) { UNUSED(isRXDataNew); UNUSED(currentTimeUs); }
int16_t rcLookup(int32_t stickDeflection, uint8_t expo) { UNUSED(expo); return (int16_t)stickDeflection; }
void resetHeadingHoldTarget(int16_t heading) { UNUSED(heading); }
void resetLandingDetectorActiveState(void) {}
int16_t rxGetChannelValue(unsigned channelNumber) { UNUSED(channelNumber); return 1500; }
bool rxIsReceivingSignal(void) { return true; }
bool rxUpdateCheck(timeUs_t currentTimeUs, timeDelta_t currentDeltaTime) { UNUSED(currentTimeUs); UNUSED(currentDeltaTime); return false; }
void servoMixer(float dT) { UNUSED(dT); }
uint16_t setDesiredThrottle(uint16_t throttle, bool allowMotorStop) { UNUSED(allowMotorStop); return throttle; }
void statsOnArm(void) {}
void statsOnDisarm(void) {}
void stopMotors(void) {}
void stopPwmAllMotors(void) {}
void systemReset(void) {}
void systemResetToBootloader(void) {}
void telemetryCheckState(void) {}
int16_t throttleStickMixedValue(void) { return 1000; }
void updateAccExtremes(void) {}
void updateActivatedModes(void) {}
void updateAdjustmentStates(bool canUseRxData) { UNUSED(canUseRxData); }
void updateFlightModeChangeBeeper(void) {}
void updateLandingStatus(timeMs_t currentTimeMs) { UNUSED(currentTimeMs); }
void updatePositionEstimator(void) {}
void updateRSSI(timeUs_t currentTimeUs) { UNUSED(currentTimeUs); }
void updateWaypointsAndNavigationMode(void) {}
void writeMotors(void) {}
void writeServos(void) {}
} // extern "C"

namespace {

class FixedWingAutoArmThrottleCheckTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        stateFlags = SMALL_ANGLE;
        flightModeFlags = 0;
        memset(&armingConfig_System, 0, sizeof(armingConfig_System));
        fakeThrottleLow = false;
        fakeMotorstopEnabled = false;
    }
};

TEST_F(FixedWingAutoArmThrottleCheckTest, MultirotorWithFixedWingAutoArmAndHighThrottleBlocksArming)
{
    armingConfig_System.fixed_wing_auto_arm = true;
    ENABLE_STATE(MULTIROTOR);
    fakeMotorstopEnabled = true;
    fakeThrottleLow = false;

    testUpdateArmingStatus();

    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));

    fakeThrottleLow = true;
    testUpdateArmingStatus();

    EXPECT_FALSE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));
}

TEST_F(FixedWingAutoArmThrottleCheckTest, NonAirplaneWithFixedWingAutoArmAndHighThrottleBlocksArming)
{
    armingConfig_System.fixed_wing_auto_arm = true;
    fakeMotorstopEnabled = true;
    fakeThrottleLow = false;

    testUpdateArmingStatus();

    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));
}

TEST_F(FixedWingAutoArmThrottleCheckTest, AirplaneWithoutMotorstopWithFixedWingAutoArmAndHighThrottleBlocksArming)
{
    armingConfig_System.fixed_wing_auto_arm = true;
    ENABLE_STATE(AIRPLANE);
    fakeMotorstopEnabled = false;
    fakeThrottleLow = false;

    testUpdateArmingStatus();

    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));
}

TEST_F(FixedWingAutoArmThrottleCheckTest, AirplaneWithMotorstopAndFixedWingAutoArmClearsThrottleFlagAtHighThrottle)
{
    armingConfig_System.fixed_wing_auto_arm = true;
    ENABLE_STATE(AIRPLANE);
    fakeMotorstopEnabled = true;
    fakeThrottleLow = false;
    ENABLE_ARMING_FLAG(ARMING_DISABLED_THROTTLE);

    testUpdateArmingStatus();

    EXPECT_FALSE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));
}

TEST_F(FixedWingAutoArmThrottleCheckTest, AirplaneWithMotorstopAndFixedWingAutoArmDisabledBlocksAtHighThrottle)
{
    armingConfig_System.fixed_wing_auto_arm = false;
    ENABLE_STATE(AIRPLANE);
    fakeMotorstopEnabled = true;
    fakeThrottleLow = false;

    testUpdateArmingStatus();

    EXPECT_TRUE(ARMING_FLAG(ARMING_DISABLED_THROTTLE));
}

} // namespace
