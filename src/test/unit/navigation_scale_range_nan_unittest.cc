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
    #include "common/log.h"
    #include "common/maths.h"
    #include "common/vector.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "fc/config.h"
    #include "fc/control_profile.h"
    #include "fc/fc_core.h"
    #include "fc/multifunction.h"
    #include "fc/rc_adjustments.h"
    #include "fc/rc_controls.h"
    #include "fc/rc_curves.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "flight/failsafe.h"
    #include "flight/imu.h"
    #include "flight/mixer.h"
    #include "flight/mixer_profile.h"
    #include "flight/pid.h"
    #include "flight/wind_estimator.h"
    #include "io/beeper.h"
    #include "io/gps.h"
    #include "navigation/navigation.h"
    #include "navigation/navigation_private.h"
    #include "navigation/navigation_pos_estimator_private.h"
    #include "navigation/rth_trackback.h"
    #include "rx/rx.h"
    #include "sensors/acceleration.h"
    #include "sensors/barometer.h"
    #include "sensors/battery.h"
    #include "sensors/diagnostics.h"
    #include "sensors/gyro.h"
    #include "sensors/rangefinder.h"
    #include "sensors/sensors.h"

    navigationFSMEvent_t testNavOnEnteringRthLanding(navigationFSMState_t previousState);
    float testMcComputeVelocityScale(float value, float maxValue, float attenuationFactor, float attenuationStart, float attenuationEnd);
    bool testEstCalculateCorrectionZ(estimationContext_t *ctx);
}

static timeUs_t g_testMicros = 1000000;
static uint32_t g_enabledSensors = SENSOR_GPS | SENSOR_BARO;

extern "C" {
    // Globals normally provided by other translation units
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;
    uint8_t multiFunctionFlags = 0;
    int16_t rcCommand[4] = {};
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    acc_t acc = {};
    attitudeEulerAngles_t attitude = {};
    fpVector3_t imuMeasuredAccelBF = {};
    gpsSolutionData_t gpsSol = {};
    rth_trackback_t rth_trackback = {};
    const batteryProfile_t *currentBatteryProfile = nullptr;
    failsafeConfig_t failsafeConfig_System = {};
    gyroConfig_t gyroConfig_System = {};
    pidProfile_t *pidProfile_ProfileCurrent = nullptr;
    rcControlsConfig_t rcControlsConfig_System = {};
    rxConfig_t rxConfig_System = {};

    timeUs_t micros(void) { return g_testMicros; }
    timeMs_t millis(void) { return g_testMicros / 1000; }
    bool sensors(uint32_t mask) { return (g_enabledSensors & mask) != 0; }

    // Stubs for unrelated subsystems referenced by navigation.c / navigation_multicopter.c / navigation_pos_estimator.c
    void _logf(logTopic_e, unsigned, const char *, ...) {}
    void abortFixedWingLaunch(void) {}
    uint32_t accGetClipCount(void) { return 0; }
    float accGetVibrationLevel(void) { return 0.0f; }
    bool accIsClipped(void) { return false; }
    bool adjustFixedWingAltitudeFromRCInput(void) { return false; }
    bool adjustFixedWingHeadingFromRCInput(void) { return false; }
    bool adjustFixedWingPositionFromRCInput(void) { return false; }
    void applyAutoSpeedThrottleDemand(int16_t *, timeUs_t) {}
    void applyFixedWingNavigationController(navigationFSMStateFlags_t, timeUs_t) {}
    void applyRoverBoatNavigationController(navigationFSMStateFlags_t, timeUs_t) {}
    float applySensorTempCompensation(int16_t, float sensorMeasurement, sensorIndex_e) { return sensorMeasurement; }
    float averageAbsGyroRates(void) { return 0.0f; }
    int32_t baroCalculateAltitude(void) { return 0; }
    bool baroIsCalibrationComplete(void) { return true; }
    void beeper(beeperMode_e) {}
    float calculateCosTiltAngle(void) { return 1.0f; }
    void calculateFixedWingInitialHoldPosition(fpVector3_t *) {}
    bool checkMixerATRequired(mixerProfileATRequest_e) { return false; }
    bool checkStickPosition(stickPositions_e) { return false; }
    void disarm(disarmReason_e) {}
    void enableFixedWingLaunchController(timeUs_t) {}
    void estimationCalculateAGL(estimationContext_t *) {}
    bool estimationCalculateCorrection_XY_FLOW(estimationContext_t *) { return false; }
    bool failsafeBypassNavigation(void) { return false; }
    bool failsafeMayRequireNavigationMode(void) { return false; }
    bool feature(uint32_t) { return false; }
    uint8_t fixedWingLaunchStatus(void) { return 0; }
    batteryState_e getBatteryState(void) { return BATTERY_OK; }
    float getEstimatedHorizontalWindSpeed(uint16_t *) { return 0.0f; }
    float getFlightTime(void) { return 0.0f; }
    hardwareSensorStatus_e getHwRangefinderStatus(void) { return HW_SENSOR_NONE; }
    uint16_t getMaxThrottle(void) { return 2000; }
    motorStatus_e getMotorStatus(void) { return MOTOR_RUNNING; }
    fpVector3_t *getRthTrackBackPosition(void) { return nullptr; }
    int getThrottleIdleValue(void) { return 1100; }
    int16_t gyroGetTemperature(void) { return 0; }
    int16_t gyroRateDps(int) { return 0; }
    void imuSetMagneticDeclination(float) {}
    void imuTransformVectorBodyToEarth(fpVector3_t *) {}
    bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
    bool isAdjustmentFunctionSelected(uint8_t) { return false; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    bool isFixedWingFlying(void) { return false; }
    bool isFixedWingLandingDetected(void) { return false; }
    bool isGPSHeadingValid(void) { return false; }
    bool isImuHeadingValid(void) { return true; }
    bool isImuReady(void) { return true; }
    bool isRollPitchStickDeflected(uint8_t) { return false; }
    bool isUsingNavigationModes(void) { return false; }
    bool mixerATIsActive(void) { return false; }
    bool mixerATUpdateState(mixerProfileATRequest_e) { return false; }
    int16_t pidAngleToRcCommand(float, int16_t) { return 0; }
    void pidResetErrorAccumulators(void) {}
    int32_t rangefinderGetLatestAltitude(void) { return -1; }
    bool rangefinderIsHealthy(void) { return false; }
    int16_t rcLookupThrottleMid(void) { return 1500; }
    void rcModeClearActivationOverride(boxId_e) {}
    boxId_e rcModeSetActivationOverride(boxId_e boxId) { return boxId; }
    void resetFixedWingAltitudeController(void) {}
    void resetFixedWingHeadingController(void) {}
    void resetFixedWingLaunchController(timeUs_t) {}
    void resetFixedWingPositionController(void) {}
    void resetRthTrackBack(void) {}
    bool rthTrackBackCanBeActivated(void) { return false; }
    bool rthTrackBackSetNewPosition(void) { return false; }
    void rthTrackBackUpdate(bool) {}
    int16_t rxGetChannelValue(unsigned) { return 1500; }
    void saveConfigAndNotify(void) {}
    uint16_t setDesiredThrottle(uint16_t throttle, bool) { return throttle; }
    void setGravityCalibration(float) {}
    void setupFixedWingAltitudeController(void) {}
    bool throttleStickIsLow(void) { return false; }
    int16_t throttleStickMixedValue(void) { return 1500; }
    void updateHeadingHoldTarget(int16_t) {}
}

TEST(NavigationScaleRangeNanTest, RthLandingZeroSlowdownSpanProducesFiniteDescentRate)
{
    memset(&posControl, 0, sizeof(posControl));
    memset(&navConfig_System, 0, sizeof(navConfig_System));

    stateFlags = ALTITUDE_CONTROL | MULTIROTOR;
    flightModeFlags = NAV_RTH_MODE;
    armingFlags = ARMED;

    posControl.flags.estHeadingStatus = EST_TRUSTED;
    posControl.flags.estPosStatus = EST_TRUSTED;
    posControl.flags.estAltStatus = EST_TRUSTED;
    posControl.flags.estAglStatus = EST_NONE;
    posControl.homeDistance = 0;
    posControl.rthState.homeTmpWaypoint.z = 0.0f;
    posControl.actualState.abs.pos.z = 500.0f;

    // Equal minalt/maxalt AND equal minalt_vspd/maxalt_vspd previously produced 0.0f / 0.0f = NaN
    navConfigMutable()->general.land_slowdown_minalt = 500;
    navConfigMutable()->general.land_slowdown_maxalt = 500;
    navConfigMutable()->general.land_minalt_vspd = 100;
    navConfigMutable()->general.land_maxalt_vspd = 100;

    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringRthLanding(NAV_STATE_RTH_LOITER_ABOVE_HOME));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.climbRateDemand));
    EXPECT_FLOAT_EQ(-100.0f, posControl.desiredState.climbRateDemand);

    // Zero span with distinct speeds: at/below minalt -> minalt_vspd; above minalt -> maxalt_vspd
    navConfigMutable()->general.land_minalt_vspd = 50;
    navConfigMutable()->general.land_maxalt_vspd = 200;

    posControl.actualState.abs.pos.z = 500.0f;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringRthLanding(NAV_STATE_RTH_LOITER_ABOVE_HOME));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.climbRateDemand));
    EXPECT_FLOAT_EQ(-50.0f, posControl.desiredState.climbRateDemand);

    posControl.actualState.abs.pos.z = 800.0f;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringRthLanding(NAV_STATE_RTH_LOITER_ABOVE_HOME));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.climbRateDemand));
    EXPECT_FLOAT_EQ(-200.0f, posControl.desiredState.climbRateDemand);

    // Inverted range (maxalt < minalt) must also remain finite
    navConfigMutable()->general.land_slowdown_minalt = 1000;
    navConfigMutable()->general.land_slowdown_maxalt = 500;
    posControl.actualState.abs.pos.z = 700.0f;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavOnEnteringRthLanding(NAV_STATE_RTH_LOITER_ABOVE_HOME));
    EXPECT_TRUE(std::isfinite(posControl.desiredState.climbRateDemand));
    EXPECT_FLOAT_EQ(-50.0f, posControl.desiredState.climbRateDemand);
}

TEST(NavigationScaleRangeNanTest, ComputeVelocityScaleZeroAttenuationSpanProducesFiniteScale)
{
    // Equal start and end with zero attenuation previously evaluated 0.0f / 0.0f = NaN
    float scaleZeroAtten = testMcComputeVelocityScale(500.0f, 1000.0f, 0.0f, 0.5f, 0.5f);
    EXPECT_TRUE(std::isfinite(scaleZeroAtten));
    EXPECT_FLOAT_EQ(0.0f, scaleZeroAtten);

    // Equal start and end with normalized == start previously evaluated 0.0f / 0.0f = NaN
    float scaleAtStep = testMcComputeVelocityScale(500.0f, 1000.0f, 0.9f, 0.5f, 0.5f);
    EXPECT_TRUE(std::isfinite(scaleAtStep));
    EXPECT_FLOAT_EQ(0.9f, scaleAtStep);

    // Below step threshold -> 0 attenuation
    float scaleBelowStep = testMcComputeVelocityScale(400.0f, 1000.0f, 0.9f, 0.5f, 0.5f);
    EXPECT_TRUE(std::isfinite(scaleBelowStep));
    EXPECT_FLOAT_EQ(0.0f, scaleBelowStep);

    // Above step threshold -> full attenuationFactor
    float scaleAboveStep = testMcComputeVelocityScale(600.0f, 1000.0f, 0.9f, 0.5f, 0.5f);
    EXPECT_TRUE(std::isfinite(scaleAboveStep));
    EXPECT_FLOAT_EQ(0.9f, scaleAboveStep);

    // Zero maxValue must not divide by zero
    float scaleZeroMax = testMcComputeVelocityScale(0.0f, 0.0f, 0.9f, 0.1f, 0.6f);
    EXPECT_TRUE(std::isfinite(scaleZeroMax));
    EXPECT_FLOAT_EQ(0.0f, scaleZeroMax);
}

TEST(NavigationScaleRangeNanTest, PosEstimatorZCorrectionZeroEpvLimitProducesFiniteCorrections)
{
    // Case 1: default_alt_sensor = BARO and inav_baro_epv = 0 with non-zero residual
    memset(&posEstimator, 0, sizeof(posEstimator));
    memset(&positionEstimationConfig_System, 0, sizeof(positionEstimationConfig_System));

    stateFlags = 0;
    armingFlags = ARMED | WAS_EVER_ARMED;

    positionEstimationConfigMutable()->default_alt_sensor = ALTITUDE_SOURCE_BARO;
    positionEstimationConfigMutable()->baro_epv = 0;
    positionEstimationConfigMutable()->max_eph_epv = 1000;
    positionEstimationConfigMutable()->w_z_baro_p = 0.35f;
    positionEstimationConfigMutable()->w_z_baro_v = 0.5f;
    positionEstimationConfigMutable()->w_z_gps_p = 0.2f;
    positionEstimationConfigMutable()->w_z_gps_v = 0.5f;

    posEstimator.est.pos.z = 90.0f;
    posEstimator.baro.alt = 100.0f;
    posEstimator.baro.updateDt = 0.05f;
    posEstimator.gps.pos.z = 120.0f;
    posEstimator.gps.updateDt = 0.1f;

    estimationContext_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.dt = 0.01f;
    ctx.newFlags = EST_BARO_VALID | EST_GPS_Z_VALID | EST_Z_VALID;

    EXPECT_TRUE(testEstCalculateCorrectionZ(&ctx));
    EXPECT_TRUE(ctx.applyCorrectionsZ);
    EXPECT_TRUE(std::isfinite(ctx.estPosCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.estVelCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.accBiasCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.newEPV));
    EXPECT_GT(ctx.estPosCorr.z, 0.0f);

    // Case 2: default_alt_sensor = GPS and inav_max_eph_epv = 0 with zero residual
    positionEstimationConfigMutable()->default_alt_sensor = ALTITUDE_SOURCE_GPS;
    positionEstimationConfigMutable()->max_eph_epv = 0;
    posEstimator.est.pos.z = 90.0f;
    posEstimator.gps.pos.z = 100.0f;
    posEstimator.baro.alt = 100.0f;

    memset(&ctx, 0, sizeof(ctx));
    ctx.dt = 0.01f;
    ctx.newFlags = EST_BARO_VALID | EST_GPS_Z_VALID | EST_Z_VALID;

    EXPECT_TRUE(testEstCalculateCorrectionZ(&ctx));
    EXPECT_TRUE(ctx.applyCorrectionsZ);
    EXPECT_TRUE(std::isfinite(ctx.estPosCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.estVelCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.accBiasCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.newEPV));
    EXPECT_GT(ctx.estPosCorr.z, 0.0f);

    // Case 3: default_alt_sensor = GPS and inav_max_eph_epv = 0 with non-zero residual
    posEstimator.gps.pos.z = 120.0f;
    posEstimator.baro.alt = 100.0f;

    memset(&ctx, 0, sizeof(ctx));
    ctx.dt = 0.01f;
    ctx.newFlags = EST_BARO_VALID | EST_GPS_Z_VALID | EST_Z_VALID;

    EXPECT_TRUE(testEstCalculateCorrectionZ(&ctx));
    EXPECT_TRUE(ctx.applyCorrectionsZ);
    EXPECT_TRUE(std::isfinite(ctx.estPosCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.estVelCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.accBiasCorr.z));
    EXPECT_TRUE(std::isfinite(ctx.newEPV));
    EXPECT_GT(ctx.estPosCorr.z, 0.0f);
}

TEST(NavigationScaleRangeNanTest, OnNewGpsDataZeroDtDoesNotPoisonVelocity)
{
    memset(&posEstimator, 0, sizeof(posEstimator));
    memset(&posControl, 0, sizeof(posControl));
    memset(&gpsSol, 0, sizeof(gpsSol));
    memset(&positionEstimationConfig_System, 0, sizeof(positionEstimationConfig_System));

    stateFlags = GPS_FIX;
    armingFlags = 0;
    gpsSol.flags.validVelNE = 0;
    gpsSol.flags.validVelD = 0;
    gpsSol.flags.validEPE = 1;
    gpsSol.eph = 100;
    gpsSol.epv = 100;

    // 1st update sets origin and initializes previous coordinates
    g_testMicros = 1000000;
    gpsSol.llh.lat = 500000000;
    gpsSol.llh.lon = 100000000;
    gpsSol.llh.alt = 1000;
    onNewGPSData();

    // 2nd update 100ms later establishes finite fallback velocity
    g_testMicros = 1100000;
    gpsSol.llh.lat = 500000100;
    gpsSol.llh.lon = 100000100;
    gpsSol.llh.alt = 1050;
    onNewGPSData();

    const float prevVelX = posEstimator.gps.vel.x;
    const float prevVelY = posEstimator.gps.vel.y;
    const float prevVelZ = posEstimator.gps.vel.z;
    EXPECT_TRUE(std::isfinite(prevVelX));
    EXPECT_TRUE(std::isfinite(prevVelY));
    EXPECT_TRUE(std::isfinite(prevVelZ));
    EXPECT_NE(0.0f, prevVelX);
    EXPECT_NE(0.0f, prevVelZ);

    // 3rd update in the exact same microsecond (dT == 0) must not produce NaN or Inf
    gpsSol.llh.lat = 500000100;
    gpsSol.llh.lon = 100000100;
    gpsSol.llh.alt = 1050;
    onNewGPSData();

    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.x));
    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.y));
    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.z));
    EXPECT_FLOAT_EQ(prevVelX, posEstimator.gps.vel.x);
    EXPECT_FLOAT_EQ(prevVelY, posEstimator.gps.vel.y);
    EXPECT_FLOAT_EQ(prevVelZ, posEstimator.gps.vel.z);

    // 4th update with changed coordinates in the exact same microsecond (dT == 0) must also not produce Inf
    gpsSol.llh.lat = 500000200;
    gpsSol.llh.lon = 100000200;
    gpsSol.llh.alt = 1100;
    onNewGPSData();

    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.x));
    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.y));
    EXPECT_TRUE(std::isfinite(posEstimator.gps.vel.z));
    EXPECT_FLOAT_EQ(prevVelX, posEstimator.gps.vel.x);
    EXPECT_FLOAT_EQ(prevVelY, posEstimator.gps.vel.y);
    EXPECT_FLOAT_EQ(prevVelZ, posEstimator.gps.vel.z);
}
