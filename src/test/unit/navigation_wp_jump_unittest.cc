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
 * Regression tests for waypoint JUMP validation and bounds safety:
 * 1. Armed out-of-range JUMP (e.g. p1=120 on a 2-WP mission) rejected on finalize
 *    and safely terminates in NAV_STATE_WAYPOINT_PRE_ACTION without UNREACHABLE().
 * 2. Multi-mission JUMP with startWpIndex + p1 >= NAV_MAX_WAYPOINTS (120) or
 *    >= 128 (int8_t signed wraparound) rejected in loadSelectedMultiMission(),
 *    navigationIsBlockingArming(), NAV_STATE_WAYPOINT_PRE_ACTION(), and
 *    getLocalPosNextWaypoint() without out-of-bounds waypointList[] reads.
 * 3. Valid single-mission (including forward JUMP uploaded before target WP) and
 *    multi-mission JUMP waypoints continue to work properly.
 * 4. Invalid/corrupt waypoint actions in PRE_ACTION safely transition to
 *    NAV_STATE_WAYPOINT_FINISHED rather than invoking UNREACHABLE().
 */

#include <cstdint>
#include <cstring>
#include <cmath>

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

    navigationFSMEvent_t testNavWaypointPreAction(navigationFSMState_t previousState);
    bool testNavGetLocalPosNextWaypoint(fpVector3_t *nextWpPos);
    void loadSelectedMultiMission(uint8_t missionIndex);

    // Globals required by navigation.c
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

    // Deterministic mock geo conversion so tests can inspect mapped waypoint coordinates directly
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

    // Minimal stubs for unrelated navigation.c link dependencies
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

navWaypoint_t makeWaypoint(uint8_t action, int32_t lat, int32_t lon, int32_t alt, int16_t p1 = 0, int16_t p2 = 0, int16_t p3 = 0, uint8_t flag = 0)
{
    navWaypoint_t wp = {};
    wp.action = action;
    wp.lat = lat;
    wp.lon = lon;
    wp.alt = alt;
    wp.p1 = p1;
    wp.p2 = p2;
    wp.p3 = p3;
    wp.flag = flag;
    return wp;
}

class NavigationWpJumpTest : public ::testing::Test {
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
        resetWaypointList();

        posControl.gpsOrigin.valid = true;
        posControl.flags.estPosStatus = EST_TRUSTED;
        posControl.flags.estAltStatus = EST_TRUSTED;
        posControl.flags.estHeadingStatus = EST_TRUSTED;
        ENABLE_STATE(GPS_FIX);
        ENABLE_STATE(GPS_FIX_HOME);
    }
};

TEST_F(NavigationWpJumpTest, ArmedOutOfRangeJumpRejectedAndPreActionSafe)
{
    // Armed, not in WP mode: upload 2-WP mission where WP2 jumps to WP#120 (stored as p1=119).
    ENABLE_ARMING_FLAG(ARMED);
    DISABLE_FLIGHT_MODE(NAV_WP_MODE);

    const navWaypoint_t wp1 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 1000, 2000, 3000, 0, 0, 0, 0);
    const navWaypoint_t wp2 = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, NAV_MAX_WAYPOINTS, 1, 0, NAV_WP_FLAG_LAST);

    setWaypoint(1, &wp1);
    setWaypoint(2, &wp2);

    // Finalizing the mission must detect the out-of-range JUMP target even while armed.
    EXPECT_FALSE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR);

    // Even if PRE_ACTION is reached directly on the bad JUMP, it must terminate cleanly
    // instead of jumping to index 119 (action == 0 -> UNREACHABLE()).
    posControl.waypointList[1].p3 = 1;
    posControl.activeWaypointIndex = 1;
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_INITIALIZE), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);
    EXPECT_EQ(posControl.activeWaypointIndex, 1);

    // Corrupt/zero action in PRE_ACTION must also safely finish instead of invoking UNREACHABLE().
    posControl.waypointList[1].action = 0;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_INITIALIZE), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);
}

TEST_F(NavigationWpJumpTest, MultiMissionPositiveOobJumpRejectedInPreActionAndNextWp)
{
    // Mission 1 occupies indices 0..(NAV_MAX_WAYPOINTS - 5), Mission 2 occupies the last 4 slots.
    const int m2Start = NAV_MAX_WAYPOINTS - 4;
    for (int i = 0; i < m2Start; i++) {
        posControl.waypointList[i] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 100 + i, 200, 1000, 0, 0, 0, i == (m2Start - 1) ? NAV_WP_FLAG_LAST : 0);
    }
    posControl.waypointList[m2Start] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 5000, 6000, 1000);
    posControl.waypointList[m2Start + 1] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 5100, 6100, 1000);
    // p1 = 4 -> startWpIndex + 4 == NAV_MAX_WAYPOINTS (positive OOB past waypointList[]!)
    posControl.waypointList[m2Start + 2] = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, 4, 1, 1);
    posControl.waypointList[m2Start + 3] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 5200, 6200, 1000, 0, 0, 0, NAV_WP_FLAG_LAST);
    posControl.multiMissionCount = 2;

    loadSelectedMultiMission(2);
    EXPECT_EQ(posControl.startWpIndex, m2Start);
    EXPECT_EQ(posControl.waypointCount, 4);
    EXPECT_FALSE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR);

    // PRE_ACTION on m2Start + 2 must reject startWpIndex + p1 == NAV_MAX_WAYPOINTS without OOB
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = m2Start + 2;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);
    EXPECT_EQ(posControl.activeWaypointIndex, m2Start + 2);

    // getLocalPosNextWaypoint() from m2Start + 1 looking ahead at JUMP m2Start + 2 must return false without OOB
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;
    posControl.activeWaypointIndex = m2Start + 1;
    fpVector3_t nextPos = {};
    EXPECT_FALSE(testNavGetLocalPosNextWaypoint(&nextPos));
}

TEST_F(NavigationWpJumpTest, MultiMissionInt8WraparoundJumpRejectedInPreActionAndNextWp)
{
    // Mission 1 occupies indices 0..49, Mission 2 occupies indices 50..53.
    const int m2Start = 50;
    for (int i = 0; i < m2Start; i++) {
        posControl.waypointList[i] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 100 + i, 200, 1000, 0, 0, 0, i == (m2Start - 1) ? NAV_WP_FLAG_LAST : 0);
    }
    posControl.waypointList[m2Start] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 7000, 8000, 1000);
    posControl.waypointList[m2Start + 1] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 7100, 8100, 1000);
    // p1 = 80 -> startWpIndex (50) + 80 = 130 >= 128 (previously wrapped int8_t to -126!)
    posControl.waypointList[m2Start + 2] = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, 80, 1, 1);
    posControl.waypointList[m2Start + 3] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 7200, 8200, 1000, 0, 0, 0, NAV_WP_FLAG_LAST);
    posControl.multiMissionCount = 2;

    loadSelectedMultiMission(2);
    EXPECT_EQ(posControl.startWpIndex, m2Start);
    EXPECT_EQ(posControl.waypointCount, 4);
    EXPECT_FALSE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR);

    // PRE_ACTION must NOT wrap activeWaypointIndex negative
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = m2Start + 2;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);
    EXPECT_EQ(posControl.activeWaypointIndex, m2Start + 2);

    // getLocalPosNextWaypoint() must also safely return false
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;
    posControl.activeWaypointIndex = m2Start + 1;
    fpVector3_t nextPos = {};
    EXPECT_FALSE(testNavGetLocalPosNextWaypoint(&nextPos));
}

TEST_F(NavigationWpJumpTest, ValidForwardAndMultiMissionJumpsWork)
{
    // Part A: Single mission with forward JUMP uploaded BEFORE its target WP (WP2 -> WP4)
    const navWaypoint_t wp1 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 1100, 2100, 3100);
    const navWaypoint_t wp2 = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, 4, 1, 0); // 1-based WP#4 -> index 3
    const navWaypoint_t wp3 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 1300, 2300, 3300);
    const navWaypoint_t wp4 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 1400, 2400, 3400, 0, 0, 0, NAV_WP_FLAG_LAST);

    setWaypoint(1, &wp1);
    setWaypoint(2, &wp2);
    setWaypoint(3, &wp3);
    setWaypoint(4, &wp4);

    EXPECT_TRUE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_NONE);
    EXPECT_EQ(posControl.waypointList[1].p1, 3);

    // Look-ahead from WP1 across active JUMP WP2 resolves to WP4 (1400, 2400, 3400)
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.waypointList[1].p3 = 1;
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;
    posControl.activeWaypointIndex = 0;
    fpVector3_t nextPos = {};
    ASSERT_TRUE(testNavGetLocalPosNextWaypoint(&nextPos));
    EXPECT_FLOAT_EQ(nextPos.x, 1400.0f);
    EXPECT_FLOAT_EQ(nextPos.y, 2400.0f);

    // Executing JUMP at WP2 (index 1) jumps to index 3 and decrements p3
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = 1;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_NONE);
    EXPECT_EQ(posControl.activeWaypointIndex, 3);
    EXPECT_EQ(posControl.waypointList[1].p3, 0);

    // Part B: Multi-mission where Mission 2 starts at index 50 and jumps back to relative WP#1 (index 50)
    resetWaypointList();
    DISABLE_FLIGHT_MODE(NAV_WP_MODE);
    for (int i = 0; i < 50; i++) {
        const navWaypoint_t m1wp = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 10 + i, 20, 1000, 0, 0, 0, i == 49 ? NAV_WP_FLAG_LAST : 0);
        setWaypoint(i + 1, &m1wp);
    }
    const navWaypoint_t m2wp1 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 9000, 9100, 1000);
    const navWaypoint_t m2wp2 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 9200, 9300, 1000);
    const navWaypoint_t m2wp3 = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, 1, 2, 0); // relative WP#1 -> p1=0 -> index 50
    const navWaypoint_t m2wp4 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 9400, 9500, 1000, 0, 0, 0, NAV_WP_FLAG_LAST);
    setWaypoint(51, &m2wp1);
    setWaypoint(52, &m2wp2);
    setWaypoint(53, &m2wp3);
    setWaypoint(54, &m2wp4);
    EXPECT_TRUE(isWaypointListValid());

    posControl.multiMissionCount = 2;
    loadSelectedMultiMission(2);
    EXPECT_EQ(posControl.startWpIndex, 50);
    EXPECT_EQ(posControl.waypointCount, 4);
    EXPECT_TRUE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_NONE);

    posControl.waypointList[52].p3 = 2;
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;
    posControl.activeWaypointIndex = 51;
    ASSERT_TRUE(testNavGetLocalPosNextWaypoint(&nextPos));
    EXPECT_FLOAT_EQ(nextPos.x, 9000.0f);
    EXPECT_FLOAT_EQ(nextPos.y, 9100.0f);

    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = 52;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_NONE);
    EXPECT_EQ(posControl.activeWaypointIndex, 50);
    EXPECT_EQ(posControl.waypointList[52].p3, 1);
}

TEST_F(NavigationWpJumpTest, NonGeoJumpTargetAndInvalidRepeatRejected)
{
    // WP1 = SET_POI (non-geo), WP2 = WAYPOINT, WP3 = JUMP targeting WP1 (non-geo)
    const navWaypoint_t wp1 = makeWaypoint(NAV_WP_ACTION_SET_POI, 1000, 2000, 0);
    const navWaypoint_t wp2 = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 1100, 2100, 1000);
    const navWaypoint_t wp3 = makeWaypoint(NAV_WP_ACTION_JUMP, 0, 0, 0, 1, 1, 0, NAV_WP_FLAG_LAST);

    setWaypoint(1, &wp1);
    setWaypoint(2, &wp2);
    setWaypoint(3, &wp3);

    EXPECT_FALSE(isWaypointListValid());
    EXPECT_EQ(navigationIsBlockingArming(nullptr), NAV_ARMING_BLOCKER_JUMP_WAYPOINT_ERROR);

    posControl.waypointList[2].p3 = 1;
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = 2;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);

    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;
    posControl.activeWaypointIndex = 1;
    fpVector3_t nextPos = {};
    EXPECT_FALSE(testNavGetLocalPosNextWaypoint(&nextPos));

    // Also reject invalid negative jump counter p3 == -2 (p2 == -2)
    posControl.waypointList[0].action = NAV_WP_ACTION_WAYPOINT;
    posControl.waypointList[2].p2 = -2;
    posControl.waypointList[2].p3 = -2;
    posControl.navState = NAV_STATE_WAYPOINT_PRE_ACTION;
    posControl.activeWaypointIndex = 2;
    EXPECT_EQ(testNavWaypointPreAction(NAV_STATE_WAYPOINT_NEXT), NAV_FSM_EVENT_SWITCH_TO_WAYPOINT_FINISHED);
}

TEST_F(NavigationWpJumpTest, SetActiveWaypointIndexBoundsChecked)
{
    const int m2Start = NAV_MAX_WAYPOINTS - 5;
    for (int i = 0; i < m2Start; i++) {
        posControl.waypointList[i] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 100 + i, 200, 1000, 0, 0, 0, i == (m2Start - 1) ? NAV_WP_FLAG_LAST : 0);
    }
    for (int i = m2Start; i < NAV_MAX_WAYPOINTS; i++) {
        posControl.waypointList[i] = makeWaypoint(NAV_WP_ACTION_WAYPOINT, 500 + i, 600, 1000, 0, 0, 0, i == (NAV_MAX_WAYPOINTS - 1) ? NAV_WP_FLAG_LAST : 0);
    }
    posControl.multiMissionCount = 2;
    loadSelectedMultiMission(2);

    ENABLE_ARMING_FLAG(ARMED);
    ENABLE_FLIGHT_MODE(NAV_WP_MODE);
    posControl.navState = NAV_STATE_WAYPOINT_IN_PROGRESS;

    // Out-of-bounds and int8_t wraparound relative indexes must be rejected
    EXPECT_FALSE(navSetActiveWaypointIndex(5));
    EXPECT_FALSE(navSetActiveWaypointIndex(20));
    EXPECT_FALSE(navSetActiveWaypointIndex(130));
    EXPECT_EQ(posControl.activeWaypointIndex, m2Start);

    // Valid relative index inside Mission 2 succeeds
    EXPECT_TRUE(navSetActiveWaypointIndex(4));
    EXPECT_EQ(posControl.activeWaypointIndex, m2Start + 4);
}

} // namespace
