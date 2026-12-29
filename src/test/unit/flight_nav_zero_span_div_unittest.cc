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
    #include <math.h>
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/filter.h"
    #include "common/fp_pid.h"
    #include "common/maths.h"
    #include "common/vector.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/control_profile.h"
    #include "fc/fc_core.h"
    #include "fc/multifunction.h"
    #include "fc/rc_adjustments.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_curves.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/adaptive_filter.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/kalman.h"
    #include "flight/mixer.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"
    #include "flight/smith_predictor.h"
    #include "flight/wind_estimator.h"
    #include "io/beeper.h"
    #include "io/gps.h"
    #include "navigation/navigation.h"
    #include "navigation/navigation_private.h"
    #include "navigation/navigation_vtol_mc_protection.h"
    #include "navigation/rth_trackback.h"
    #include "navigation/sqrt_controller.h"
    #include "programming/logic_condition.h"
    #include "rx/rx.h"
    #include "sensors/acceleration.h"
    #include "sensors/battery.h"
    #include "sensors/diagnostics.h"
    #include "sensors/gyro.h"
    #include "sensors/pitotmeter.h"
    #include "sensors/rangefinder.h"

    float testComputePidLevelTarget(flight_dynamics_index_t axis);
    float testComputeAutoTransitionTargetPidLevelTarget(const pidProfile_t *targetPidProfile, bool targetIsFixedWing, flight_dynamics_index_t axis);
    void testResetMcAccelControllerState(float breakingBoostFactor);
    void testUpdatePositionAccelControllerMC(timeDelta_t deltaMicros, float maxAccelLimit, float maxSpeed);
    void testGetLastMcAccelTargets(float *outX, float *outY);
    navigationFSMEvent_t testNavOnEnteringWaypointInProgress(navigationFSMState_t previousState);
    navigationFSMEvent_t testNavOnEnteringFwLandingApproach(navigationFSMState_t previousState);

    extern pidProfile_t pidProfile_Storage[];
    extern const pidProfile_t pgResetTemplate_pidProfile;
    extern const navConfig_t pgResetTemplate_navConfig;
    extern const navFwAutolandConfig_t pgResetTemplate_navFwAutolandConfig;
}

extern "C" {
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;
    int16_t rcCommand[4] = {};
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    attitudeEulerAngles_t attitude = {};
    fpVector3_t HeadVecEFFiltered = {};
    gyro_t gyro = {};
    const controlConfig_t *currentControlProfile = nullptr;
    const batteryProfile_t *currentBatteryProfile = nullptr;
    mixerConfig_t currentMixerConfig;
    bool isMixerTransitionMixing = false;
    systemConfig_t systemConfig_System = {};
    systemConfig_t systemConfig_Copy = {};
    gpsSolutionData_t gpsSol = {};
    uint32_t GPS_distanceToHome = 0;
    int16_t GPS_directionToHome = 0;
    int16_t GPS_home_alt = 0;
    gpsLocation_t GPS_home = {};

    // PID / sensor / mixer stubs not exercised by the tested functions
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
    bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
    bool isFwAutoModeActive(boxId_e) { return false; }
    timeMs_t millis(void) { return 1000; }
    timeUs_t micros(void) { return 1000000; }
    float navPidApply3(pidController_t *, const float setpoint, const float measurement, const float, const float outMin, const float outMax, const pidControllerFlags_e, const float, const float)
    {
        return constrainf(setpoint - measurement, outMin, outMax);
    }
    float navPidApply2(pidController_t *pid, const float setpoint, const float measurement, const float dt, const float outMin, const float outMax, const pidControllerFlags_e pidFlags)
    {
        return navPidApply3(pid, setpoint, measurement, dt, outMin, outMax, pidFlags, 1.0f, 1.0f);
    }
    void navPidInit(pidController_t *pid, float, float, float, float, float, float) { memset(pid, 0, sizeof(*pid)); }
    void navPidReset(pidController_t *pid) { memset(pid, 0, sizeof(*pid)); }
    int16_t rxGetChannelValue(unsigned) { return 1500; }
    bool sensors(uint32_t) { return false; }
    bool feature(uint32_t) { return false; }
    void beeper(beeperMode_e) {}
    void beeperConfirmationBeeps(uint8_t) {}
    bool isRollPitchStickDeflected(uint8_t) { return false; }
    bool navigationVtolMcProtectionIsNavActive(void) { return false; }

    // Globals and stubs required to link flight/pid.c, navigation/navigation_multicopter.c, and navigation/navigation.c
    acc_t acc = {};
    uint8_t multiFunctionFlags = 0;
    int nextMixerProfileIndex = 0;
    mixerProfileAT_t mixerProfileAT = {};
    rth_trackback_t rth_trackback = {};
    controlConfig_t controlProfiles_SystemArray[MAX_CONTROL_PROFILE_COUNT] = {};
    mixerProfile_t mixerProfiles_SystemArray[MAX_MIXER_PROFILE_COUNT] = {};
    failsafeConfig_t failsafeConfig_System = {};
    positionEstimationConfig_t positionEstimationConfig_System = {};
    rcControlsConfig_t rcControlsConfig_System = {};
    rxConfig_t rxConfig_System = {};

    const pgRegistry_t *pgFind(pgn_t) { return nullptr; }
    void saveConfigAndNotify(void) {}
    uint8_t getConfigProfile(void) { return 0; }
    bool checkStickPosition(stickPositions_e) { return false; }
    int16_t throttleStickMixedValue(void) { return 1000; }
    bool throttleStickIsLow(void) { return true; }
    int16_t rcLookupThrottleMid(void) { return 1500; }
    void disarm(disarmReason_e) {}
    bool areSensorsCalibrating(void) { return false; }
    float getFlightTime(void) { return 0.0f; }
    boxId_e rcModeSetActivationOverride(boxId_e boxId) { return boxId; }
    void rcModeClearActivationOverride(boxId_e) {}
    bool isModeActivationConditionPresent(boxId_e) { return false; }
    bool isUsingNavigationModes(void) { return false; }
    bool isAdjustmentFunctionSelected(uint8_t) { return false; }
    batteryState_e getBatteryState(void) { return BATTERY_OK; }
    int16_t gyroRateDps(int) { return 0; }
    float averageAbsGyroRates(void) { return 0.0f; }
    int32_t rangefinderGetLatestAltitude(void) { return -1; }
    bool rangefinderIsHealthy(void) { return false; }
    hardwareSensorStatus_e getHwRangefinderStatus(void) { return HW_SENSOR_NONE; }
    bool checkMixerATRequired(mixerProfileATRequest_e) { return false; }
    bool mixerATUpdateState(mixerProfileATRequest_e) { return false; }
    bool mixerATIsActive(void) { return false; }
    bool mixerATWasAborted(void) { return false; }
    bool mixerATWasAbortedByAirspeedTimeout(void) { return false; }
    float mixerATGetFwAuthorityScale(void) { return 1.0f; }
    bool mixerATManualFwToMcProtectionIsLatched(void) { return false; }
    bool mixerATFwToMcProtectionAirspeedConfirmed(void) { return false; }
    bool outputProfileDirectSwitchImmediate(int) { return false; }
    bool checkMixerProfileHotSwitchAvalibility(void) { return false; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    float getEstimatedHorizontalWindSpeed(uint16_t *) { return 0.0f; }
    bool failsafeMayRequireNavigationMode(void) { return false; }
    bool failsafeBypassNavigation(void) { return false; }
    uint16_t setDesiredThrottle(uint16_t throttle, bool) { return throttle; }
    motorStatus_e getMotorStatus(void) { return MOTOR_RUNNING; }
    bool isGPSHeadingValid(void) { return true; }
    uint8_t fixedWingLaunchStatus(void) { return 0; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    void applyAutoSpeedThrottleDemand(int16_t *, timeUs_t) {}
    bool isFixedWingFlying(void) { return true; }
    void setupFixedWingAltitudeController(void) {}
    void resetFixedWingAltitudeController(void) {}
    void resetFixedWingPositionController(void) {}
    void resetFixedWingHeadingController(void) {}
    bool adjustFixedWingAltitudeFromRCInput(void) { return false; }
    bool adjustFixedWingHeadingFromRCInput(void) { return false; }
    bool adjustFixedWingPositionFromRCInput(void) { return false; }
    void applyFixedWingNavigationController(navigationFSMStateFlags_t, timeUs_t) {}
    bool isFixedWingLandingDetected(void) { return false; }
    void calculateFixedWingInitialHoldPosition(fpVector3_t *) {}
    void resetFixedWingLaunchController(timeUs_t) {}
    void enableFixedWingLaunchController(timeUs_t) {}
    void abortFixedWingLaunch(void) {}
    void applyRoverBoatNavigationController(navigationFSMStateFlags_t, timeUs_t) {}
    bool rthTrackBackCanBeActivated(void) { return false; }
    bool rthTrackBackSetNewPosition(void) { return false; }
    void rthTrackBackUpdate(bool) {}
    fpVector3_t *getRthTrackBackPosition(void) { return nullptr; }
    void resetRthTrackBack(void) {}
    bool navigationVtolMcProtectionIsVtolMcMode(void) { return false; }
    vtolMcProtectionThrottleBounds_t navigationVtolMcProtectionGetThrottleBounds(int16_t, int16_t, int16_t)
    {
        vtolMcProtectionThrottleBounds_t bounds = {};
        return bounds;
    }
    bool navigationVtolMcProtectionShouldFreezeAltitudeIntegrator(void) { return false; }
    int16_t navigationVtolMcProtectionApplyBailoutThrottle(int16_t requestedThrottle, const vtolMcProtectionThrottleBounds_t *, int16_t) { return requestedThrottle; }
    bool navigationVtolMcProtectionApplyCapture(uint32_t) { return false; }
    void navigationVtolMcProtectionResetCapture(void) {}
    bool navigationVtolMcProtectionApplySoftAltitudeCapture(uint32_t) { return false; }
    bool navigationVtolMcProtectionLandingSettleConditionsMet(const fpVector3_t *) { return false; }
    bool navigationVtolMcProtectionLandingSettleReady(const fpVector3_t *) { return false; }
    bool navigationVtolMcProtectionLandingDescentNeedsResettle(void) { return false; }
    void navigationVtolMcProtectionResetLandingSettle(void) {}
    void navigationVtolMcProtectionPublishThrottleDebug(const vtolMcProtectionThrottleBounds_t *, int16_t) {}
    void sqrtControllerInit(sqrt_controller_t *controller, const float, const float, const float, const float)
    {
        memset(controller, 0, sizeof(*controller));
    }
    float sqrtControllerApply(sqrt_controller_t *, float target, float measurement, float) { return target - measurement; }
}

namespace {

class FlightNavZeroSpanDivTest : public ::testing::Test {
protected:
    batteryProfile_t battProfile;

    void SetUp() override
    {
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        memset(rcCommand, 0, sizeof(rcCommand));
        memset(&attitude, 0, sizeof(attitude));
        memset(&posControl, 0, sizeof(posControl));
        memset(&battProfile, 0, sizeof(battProfile));
        memset(&GPS_home, 0, sizeof(GPS_home));

        pidProfile_Storage[0] = pgResetTemplate_pidProfile;
        pidProfile_ProfileCurrent = &pidProfile_Storage[0];
        *navConfigMutable() = pgResetTemplate_navConfig;
#ifdef USE_FW_AUTOLAND
        *navFwAutolandConfigMutable() = pgResetTemplate_navFwAutolandConfig;
#endif
        currentBatteryProfile = &battProfile;
        battProfile.nav.fw.cruise_throttle = 1500;
        navConfigMutable()->fw.minThrottleDownPitchAngle = 50;
    }
};

TEST_F(FlightNavZeroSpanDivTest, FwAngleLevelTargetGuardsCruiseThrottleAtOrBelowPwmMin)
{
    ENABLE_STATE(AIRPLANE);
    ENABLE_FLIGHT_MODE(ANGLE_MODE);
    rcCommand[PITCH] = 0;
    rcCommand[THROTTLE] = PWM_RANGE_MIN;

    // Glider configuration: nav_fw_cruise_thr == PWM_RANGE_MIN (1000)
    battProfile.nav.fw.cruise_throttle = PWM_RANGE_MIN;
    EXPECT_FLOAT_EQ(0.0f, testComputePidLevelTarget(FD_PITCH));
    EXPECT_FLOAT_EQ(0.0f, testComputeAutoTransitionTargetPidLevelTarget(pidProfile(), true, FD_PITCH));

    // Also guarded if cruise_throttle < PWM_RANGE_MIN
    battProfile.nav.fw.cruise_throttle = PWM_RANGE_MIN - 50;
    EXPECT_FLOAT_EQ(0.0f, testComputePidLevelTarget(FD_PITCH));
    EXPECT_FLOAT_EQ(0.0f, testComputeAutoTransitionTargetPidLevelTarget(pidProfile(), true, FD_PITCH));

    // Normal cruise_throttle > PWM_RANGE_MIN applies minThrottleDownPitchAngle at min throttle
    battProfile.nav.fw.cruise_throttle = 1500;
    EXPECT_FLOAT_EQ(50.0f, testComputePidLevelTarget(FD_PITCH));
    EXPECT_FLOAT_EQ(50.0f, testComputeAutoTransitionTargetPidLevelTarget(pidProfile(), true, FD_PITCH));
}

TEST_F(FlightNavZeroSpanDivTest, McBrakingBoostGuardsZeroAndInvertedSpeedSpanWithoutNaN)
{
    ENABLE_STATE(NAV_CRUISE_BRAKING_BOOST);
    navConfigMutable()->mc.braking_boost_speed_threshold = 500;
    navConfigMutable()->mc.braking_bank_angle = 35;
    navConfigMutable()->mc.max_bank_angle = 30;
    posControl.actualState.cosYaw = 1.0f;
    posControl.actualState.sinYaw = 0.0f;
    posControl.desiredState.vel.x = 0.0f;
    posControl.desiredState.vel.y = 0.0f;

    // With deltaMicros = 20000 (0.02s), jerk limit caps unboosted accel change at 0.02 * 1700 = 34 cm/s^2.
    const float baseAccel = -34.0f;

    // max_manual_speed == braking_boost_speed_threshold, velXY == threshold -> step fallback = full boost (0.5f)
    testResetMcAccelControllerState(0.5f);
    navConfigMutable()->general.max_manual_speed = 500;
    posControl.actualState.abs.vel.x = 100.0f;
    posControl.actualState.velXY = 500.0f;
    testUpdatePositionAccelControllerMC(20000, 500.0f, 500.0f);

    float lastX = 0.0f, lastY = 0.0f;
    testGetLastMcAccelTargets(&lastX, &lastY);
    EXPECT_TRUE(std::isfinite(lastX));
    EXPECT_TRUE(std::isfinite(lastY));
    EXPECT_NEAR(baseAccel * 1.5f, lastX, 1e-3f);

    // max_manual_speed < braking_boost_speed_threshold, velXY < threshold -> step fallback = 0.0f
    testResetMcAccelControllerState(0.5f);
    navConfigMutable()->general.max_manual_speed = 400;
    posControl.actualState.abs.vel.x = 100.0f;
    posControl.actualState.velXY = 300.0f;
    testUpdatePositionAccelControllerMC(20000, 500.0f, 500.0f);

    testGetLastMcAccelTargets(&lastX, &lastY);
    EXPECT_TRUE(std::isfinite(lastX));
    EXPECT_NEAR(baseAccel * 1.0f, lastX, 1e-3f);

    // max_manual_speed < braking_boost_speed_threshold, velXY >= threshold -> step fallback = full boost (0.5f)
    testResetMcAccelControllerState(0.5f);
    navConfigMutable()->general.max_manual_speed = 400;
    posControl.actualState.abs.vel.x = 100.0f;
    posControl.actualState.velXY = 600.0f;
    testUpdatePositionAccelControllerMC(20000, 500.0f, 500.0f);

    testGetLastMcAccelTargets(&lastX, &lastY);
    EXPECT_TRUE(std::isfinite(lastX));
    EXPECT_NEAR(baseAccel * 1.5f, lastX, 1e-3f);

    // Normal ramp: max_manual_speed > threshold, velXY halfway -> boostFactor = 0.25f
    testResetMcAccelControllerState(0.5f);
    navConfigMutable()->general.max_manual_speed = 1000;
    posControl.actualState.abs.vel.x = 100.0f;
    posControl.actualState.velXY = 750.0f;
    testUpdatePositionAccelControllerMC(20000, 500.0f, 1000.0f);

    testGetLastMcAccelTargets(&lastX, &lastY);
    EXPECT_TRUE(std::isfinite(lastX));
    EXPECT_NEAR(baseAccel * 1.25f, lastX, 1e-3f);
}

TEST_F(FlightNavZeroSpanDivTest, WaypointAndFwLandingApproachGuardZeroWpInitialDistance)
{
    posControl.flags.estPosStatus = EST_TRUSTED;
    posControl.flags.estHeadingStatus = EST_TRUSTED;
    posControl.activeWaypointIndex = 0;
    posControl.waypointList[0].action = NAV_WP_ACTION_WAYPOINT;
    posControl.activeWaypoint.pos.x = 5000.0f;
    posControl.activeWaypoint.pos.y = 0.0f;
    posControl.activeWaypoint.pos.z = 2500.0f;
    posControl.activeWaypoint.bearing = 0;
    posControl.wpInitialDistance = 0.0f;
    posControl.wpInitialAltitude = 1000.0f;

    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringWaypointInProgress(NAV_STATE_WAYPOINT_INITIALIZE));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.pos.z));
    EXPECT_FLOAT_EQ(2500.0f, posControl.desiredState.pos.z);

    // Positive wpInitialDistance interpolates linearly toward target altitude
    posControl.wpInitialDistance = 10000.0f;
    posControl.activeWaypoint.pos.x = 5500.0f;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringWaypointInProgress(NAV_STATE_WAYPOINT_IN_PROGRESS));
    EXPECT_NEAR(1750.0f, posControl.desiredState.pos.z, 1e-2f);

    // NAV_STATE_FW_LANDING_APPROACH with wpInitialDistance == 0.0f falls back to target altitude
    posControl.actualState.abs.pos.x = 0.0f;
    posControl.actualState.abs.pos.y = 0.0f;
    posControl.actualState.abs.pos.z = 10000.0f;
    posControl.fwLandState.approachSettingIdx = 0;
    posControl.fwLandState.landCurrentWp = FW_AUTOLAND_WP_LAND;
    posControl.fwLandState.landWaypoints[FW_AUTOLAND_WP_LAND].x = 5000.0f;
    posControl.fwLandState.landWaypoints[FW_AUTOLAND_WP_LAND].y = 0.0f;
    posControl.fwLandState.landWaypoints[FW_AUTOLAND_WP_LAND].z = 1500.0f;
    posControl.activeWaypoint.pos.x = 5000.0f;
    posControl.activeWaypoint.pos.y = 0.0f;
    posControl.activeWaypoint.pos.z = 1500.0f;
    posControl.activeWaypoint.bearing = 0;
    posControl.wpInitialDistance = 0.0f;
    posControl.wpInitialAltitude = 10000.0f;

    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringFwLandingApproach(NAV_STATE_FW_LANDING_CLIMB_TO_LOITER));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.pos.z));
    EXPECT_FLOAT_EQ(1500.0f, posControl.desiredState.pos.z);
}

}  // namespace
