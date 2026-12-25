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

/*
 * Regression tests for fixed-wing autoland approach config bounds safety:
 * 1. Multi-mission indices 1..9 map to [MAX_SAFE_HOMES .. MAX_SAFE_HOMES + 8]
 *    (8..16 with USE_SAFE_HOME; 0..8 without USE_SAFE_HOME) and enter FW
 *    autoland cleanly when an approach heading is configured.
 * 2. Multi-mission indices >= 10 (10, 15, 127, 255) must NOT read past
 *    fwAutolandApproachConfig[MAX_FW_LAND_APPOACH_SETTINGS] or overflow int8_t.
 * 3. SafeHome indices 0..MAX_SAFE_HOMES-1 enter FW autoland cleanly during RTH,
 *    while out-of-range SafeHome index >= MAX_SAFE_HOMES is rejected without
 *    aliasing mission approach settings or reading OOB.
 */

#include <cstdint>
#include <cstring>

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"

    #include "build/debug.h"
    #include "common/axis.h"
    #include "common/fp_pid.h"
    #include "common/maths.h"
    #include "common/time.h"
    #include "config/feature.h"
    #include "config/parameter_group.h"
    #include "config/parameter_group_ids.h"
    #include "fc/config.h"
    #include "fc/fc_core.h"
    #include "fc/multifunction.h"
    #include "fc/rc_adjustments.h"
    #include "fc/rc_controls.h"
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
    #define _Static_assert static_assert
    #include "navigation/navigation_private.h"
    #undef _Static_assert
    #include "navigation/rth_trackback.h"
    #include "rx/rx.h"
    #include "sensors/battery.h"
    #include "sensors/diagnostics.h"
    #include "sensors/gyro.h"
    #include "sensors/rangefinder.h"
    #include "sensors/sensors.h"

    navigationFSMEvent_t testNavRthLanding(navigationFSMState_t previousState);

    uint32_t armingFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t stateFlags = 0;
    uint8_t multiFunctionFlags = 0;
    int16_t rcCommand[4] = {};
    int32_t debug[DEBUG32_VALUE_COUNT] = {};
    uint8_t debugMode = 0;
    attitudeEulerAngles_t attitude = {};
    rth_trackback_t rth_trackback = {};

    static pidProfile_t pidProfileInstance = {};
    pidProfile_t *pidProfile_ProfileCurrent = &pidProfileInstance;

    static batteryProfile_t batteryProfileInstance = {};
    const batteryProfile_t *currentBatteryProfile = &batteryProfileInstance;

    rcControlsConfig_t rcControlsConfig_System = {};
    rcControlsConfig_t rcControlsConfig_Copy = {};
    rxConfig_t rxConfig_System = {};
    rxConfig_t rxConfig_Copy = {};
    positionEstimationConfig_t positionEstimationConfig_System = {};
    positionEstimationConfig_t positionEstimationConfig_Copy = {};

    bool checkMixerATRequired(mixerProfileATRequest_e required_action) { (void)required_action; return false; }
    bool mixerATUpdateState(mixerProfileATRequest_e required_action) { (void)required_action; return false; }
    bool mixerATIsActive(void) { return false; }

    bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv)
    {
        (void)origin;
        (void)altConv;
        pos->x = (float)llh->lat;
        pos->y = (float)llh->lon;
        pos->z = (float)llh->alt;
        return true;
    }

    bool geoConvertLocalToGeodetic(gpsLocation_t *llh, const gpsOrigin_t *origin, const fpVector3_t *pos)
    {
        (void)origin;
        llh->lat = (int32_t)pos->x;
        llh->lon = (int32_t)pos->y;
        llh->alt = (int32_t)pos->z;
        return true;
    }

    timeUs_t micros(void) { return 1000000; }
    timeMs_t millis(void) { return 1000; }
    bool feature(uint32_t mask) { (void)mask; return false; }
    bool sensors(uint32_t mask) { (void)mask; return false; }
    void beeper(beeperMode_e mode) { (void)mode; }
    void disarm(disarmReason_e reason) { (void)reason; }
    void saveConfigAndNotify(void) {}
    bool IS_RC_MODE_ACTIVE(boxId_e boxId) { (void)boxId; return false; }
    bool isAdjustmentFunctionSelected(uint8_t adjustmentFunction) { (void)adjustmentFunction; return false; }
    bool isUsingNavigationModes(void) { return false; }
    boxId_e rcModeSetActivationOverride(boxId_e boxId) { return boxId; }
    void rcModeClearActivationOverride(boxId_e boxId) { (void)boxId; }
    bool areSticksDeflected(void) { return false; }
    bool isRollPitchStickDeflected(uint8_t deadband) { (void)deadband; return false; }
    bool throttleStickIsLow(void) { return false; }
    int16_t throttleStickMixedValue(void) { return 1500; }
    int getThrottleIdleValue(void) { return 1100; }
    bool checkStickPosition(stickPositions_e stickPos) { (void)stickPos; return false; }
    int16_t rxGetChannelValue(unsigned channelNumber) { (void)channelNumber; return 1500; }
    float calculateCosTiltAngle(void) { return 1.0f; }
    int16_t gyroRateDps(int axis) { (void)axis; return 0; }
    float averageAbsGyroRates(void) { return 0.0f; }
    void pidResetErrorAccumulators(void) {}
    bool isGPSHeadingValid(void) { return true; }
    bool failsafeBypassNavigation(void) { return false; }
    bool failsafeMayRequireNavigationMode(void) { return false; }
    batteryState_e getBatteryState(void) { return BATTERY_OK; }
    bool isEstimatedWindSpeedValid(void) { return false; }
    float getEstimatedHorizontalWindSpeed(uint16_t *angle) { (void)angle; return 0.0f; }
    float getFlightTime(void) { return 0.0f; }
    hardwareSensorStatus_e getHwRangefinderStatus(void) { return HW_SENSOR_NONE; }
    int32_t rangefinderGetLatestAltitude(void) { return -1; }
    bool rangefinderIsHealthy(void) { return false; }
    motorStatus_e getMotorStatus(void) { return MOTOR_RUNNING; }
    bool isFixedwingAutoSpeedActive(void) { return false; }
    void navPidInit(pidController_t *pid, float _kP, float _kI, float _kD, float _kFF, float _dCutHz, float _dTermLpfHz)
    {
        (void)pid; (void)_kP; (void)_kI; (void)_kD; (void)_kFF; (void)_dCutHz; (void)_dTermLpfHz;
    }
    float getSqrtControllerVelocity(float targetAltitude, timeDelta_t deltaMicros)
    {
        (void)targetAltitude; (void)deltaMicros;
        return 0.0f;
    }

    void resetFixedWingAltitudeController(void) {}
    void setupFixedWingAltitudeController(void) {}
    void resetFixedWingHeadingController(void) {}
    void resetFixedWingPositionController(void) {}
    void calculateFixedWingInitialHoldPosition(fpVector3_t *pos) { memset(pos, 0, sizeof(*pos)); }
    bool adjustFixedWingAltitudeFromRCInput(void) { return false; }
    bool adjustFixedWingHeadingFromRCInput(void) { return false; }
    bool adjustFixedWingPositionFromRCInput(void) { return false; }
    void applyFixedWingNavigationController(navigationFSMStateFlags_t flags, timeUs_t now) { (void)flags; (void)now; }
    void applyAutoSpeedThrottleDemand(int16_t *throttleCommand, timeUs_t now) { (void)throttleCommand; (void)now; }
    bool isFixedWingFlying(void) { return true; }
    bool isFixedWingLandingDetected(void) { return false; }
    void resetFixedWingLaunchController(timeUs_t now) { (void)now; }
    void enableFixedWingLaunchController(timeUs_t now) { (void)now; }
    uint8_t fixedWingLaunchStatus(void) { return 0; }
    void abortFixedWingLaunch(void) {}

    void resetMulticopterAltitudeController(void) {}
    void setupMulticopterAltitudeController(void) {}
    void resetMulticopterHeadingController(void) {}
    void resetMulticopterPositionController(void) {}
    void resetMulticopterBrakingMode(void) {}
    void calculateMulticopterInitialHoldPosition(fpVector3_t *pos) { memset(pos, 0, sizeof(*pos)); }
    bool adjustMulticopterAltitudeFromRCInput(void) { return false; }
    bool adjustMulticopterHeadingFromRCInput(void) { return false; }
    bool adjustMulticopterPositionFromRCInput(int16_t rcPitchAdjustment, int16_t rcRollAdjustment)
    {
        (void)rcPitchAdjustment; (void)rcRollAdjustment;
        return false;
    }
    void applyMulticopterNavigationController(navigationFSMStateFlags_t flags, timeUs_t now) { (void)flags; (void)now; }
    void applyRoverBoatNavigationController(navigationFSMStateFlags_t flags, timeUs_t now) { (void)flags; (void)now; }
    bool isMulticopterFlying(void) { return true; }
    bool isMulticopterLandingDetected(void) { return false; }

    void resetRthTrackBack(void) {}
    bool rthTrackBackCanBeActivated(void) { return false; }
    bool rthTrackBackSetNewPosition(void) { return false; }
    void rthTrackBackUpdate(bool forced) { (void)forced; }
    fpVector3_t *getRthTrackBackPosition(void) { return NULL; }
}

namespace {

class NavigationFwAutolandApproachTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        armingFlags = 0;
        flightModeFlags = 0;
        stateFlags = 0;
        multiFunctionFlags = 0;
        memset(&posControl, 0, sizeof(posControl));
        memset(&GPS_home, 0, sizeof(GPS_home));
        memset(&navConfig_System, 0, sizeof(navConfig_System));
        memset(rcCommand, 0, sizeof(rcCommand));
        resetFwAutolandApproach(-1);

        ENABLE_ARMING_FLAG(ARMED);
        ENABLE_STATE(AIRPLANE);
        ENABLE_STATE(ALTITUDE_CONTROL);
        ENABLE_STATE(GPS_FIX);
        ENABLE_STATE(GPS_FIX_HOME);
        posControl.gpsOrigin.valid = true;
        posControl.flags.estPosStatus = EST_TRUSTED;
        posControl.flags.estAltStatus = EST_TRUSTED;
        posControl.flags.estHeadingStatus = EST_TRUSTED;
        posControl.actualState.abs.pos.z = 5000.0f;
        navConfigMutable()->general.land_minalt_vspd = 50;
        navConfigMutable()->general.land_maxalt_vspd = 200;
        navConfigMutable()->general.land_slowdown_minalt = 500;
        navConfigMutable()->general.land_slowdown_maxalt = 2000;
#ifdef USE_SAFE_HOME
        posControl.safehomeState.index = -1;
#endif
    }

    void configureApproach(int idx, int16_t heading1, int32_t approachAlt, int32_t landAlt)
    {
        ASSERT_GE(idx, 0);
        ASSERT_LT(idx, MAX_FW_LAND_APPOACH_SETTINGS);
        navFwAutolandApproach_t *cfg = fwAutolandApproachConfigMutable(idx);
        cfg->landApproachHeading1 = heading1;
        cfg->approachAlt = approachAlt;
        cfg->landAlt = landAlt;
        cfg->isSeaLevelRef = false;
    }
};

TEST_F(NavigationFwAutolandApproachTest, ValidMultiMissionFirstAndLastSlotsEnterFwLanding)
{
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);

    // Mission 1 -> index MAX_SAFE_HOMES + 0
    configureApproach(MAX_SAFE_HOMES + 0, 90, 4000, 500);
    posControl.loadedMultiMissionIndex = 1;
    EXPECT_EQ(NAV_FSM_EVENT_SWITCH_TO_NAV_STATE_FW_LANDING, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));
    EXPECT_EQ(static_cast<uint8_t>(MAX_SAFE_HOMES + 0), posControl.fwLandState.approachSettingIdx);
    EXPECT_EQ(4000, posControl.fwLandState.landAproachAltAgl);
    EXPECT_EQ(500, posControl.fwLandState.landAltAgl);
    EXPECT_TRUE(posControl.fwLandState.landWp);

    // Mission 9 -> last valid index MAX_SAFE_HOMES + 8 == MAX_FW_LAND_APPOACH_SETTINGS - 1
    configureApproach(MAX_SAFE_HOMES + 8, 270, 6000, 300);
    posControl.loadedMultiMissionIndex = 9;
    EXPECT_EQ(NAV_FSM_EVENT_SWITCH_TO_NAV_STATE_FW_LANDING, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));
    EXPECT_EQ(static_cast<uint8_t>(MAX_SAFE_HOMES + 8), posControl.fwLandState.approachSettingIdx);
    EXPECT_EQ(6000, posControl.fwLandState.landAproachAltAgl);
    EXPECT_EQ(300, posControl.fwLandState.landAltAgl);
}

TEST_F(NavigationFwAutolandApproachTest, MultiMissionIndexTenAndAboveRejectedWithoutOob)
{
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);

    // Populate all valid slots so only bounds checking prevents entering FW landing.
    for (int i = 0; i < MAX_FW_LAND_APPOACH_SETTINGS; i++) {
        configureApproach(i, 180, 5000, 200);
    }

    const uint8_t oobMissionIndices[] = { 10, 15, 127, 255 };
    for (uint8_t missionIndex : oobMissionIndices) {
        posControl.loadedMultiMissionIndex = missionIndex;
        posControl.fwLandState.approachSettingIdx = 0;
        EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavRthLanding(NAV_STATE_RTH_INITIALIZE))
            << "Expected safe fallback for loadedMultiMissionIndex=" << static_cast<int>(missionIndex);
    }
}

#ifdef USE_SAFE_HOME
TEST_F(NavigationFwAutolandApproachTest, SafeHomeValidAndOutOfRangeIndicesHandledSafely)
{
    DISABLE_FLIGHT_MODE(NAV_WP_MODE);
    ENABLE_FLIGHT_MODE(NAV_RTH_MODE);

    // Populate all slots including Mission 1 slot (index MAX_SAFE_HOMES == 8).
    configureApproach(0, 45, 3500, 100);
    configureApproach(MAX_SAFE_HOMES - 1, 135, 4500, 150);
    configureApproach(MAX_SAFE_HOMES, 225, 5500, 250);

    // First valid SafeHome (0)
    posControl.safehomeState.index = 0;
    EXPECT_EQ(NAV_FSM_EVENT_SWITCH_TO_NAV_STATE_FW_LANDING, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));
    EXPECT_EQ(0u, posControl.fwLandState.approachSettingIdx);
    EXPECT_FALSE(posControl.fwLandState.landWp);

    // Last valid SafeHome (MAX_SAFE_HOMES - 1 == 7)
    posControl.safehomeState.index = MAX_SAFE_HOMES - 1;
    EXPECT_EQ(NAV_FSM_EVENT_SWITCH_TO_NAV_STATE_FW_LANDING, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));
    EXPECT_EQ(static_cast<uint8_t>(MAX_SAFE_HOMES - 1), posControl.fwLandState.approachSettingIdx);

    // Out-of-range SafeHome index == MAX_SAFE_HOMES (8) must NOT alias Mission 1's config
    posControl.safehomeState.index = MAX_SAFE_HOMES;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));

    // Out-of-range SafeHome index >= MAX_FW_LAND_APPOACH_SETTINGS (17) must NOT read OOB
    posControl.safehomeState.index = MAX_FW_LAND_APPOACH_SETTINGS;
    EXPECT_EQ(NAV_FSM_EVENT_NONE, testNavRthLanding(NAV_STATE_RTH_INITIALIZE));
}
#endif

} // namespace
