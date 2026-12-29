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
 * along with INAV. If not, see <http://www.gnu.org/licenses/>.
 */

#include "gtest/gtest.h"

#include <cmath>
#include <vector>

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>

    #include "common/maths.h"
    #include "common/vector.h"
    #include "fc/rc_modes.h"
    #include "fc/runtime_config.h"
    #include "io/gps.h"
    #include "navigation/navigation.h"
    #include "navigation/navigation_private.h"
    #include "scheduler/scheduler.h"

    void testGeozoneResetState(void);
    void testGeoZoneInit(void);
    uint8_t testGeozoneGetActiveCount(void);
    uint8_t testGeozoneGetMaxRthWaypoints(void);
    uint8_t testGeozoneGetMaxGeozones(void);
    int8_t testCalcRthCourse(fpVector3_t *waypoints, uint8_t maxWaypoints, const fpVector3_t *point, fpVector3_t *target);
    void testPerformeFenceActionForActiveZone(uint8_t zoneIdx, fpVector3_t *intersection);
    uint8_t testGetZonesForPosLimited(uint8_t maxZones, const fpVector3_t *pos, bool ignoreAltitude);
    int testGeozoneGetActionState(void);
    void testGeozoneSetRthWaypointsState(uint8_t count, uint8_t index);
    uint8_t testGeozoneGetRthWaypointIndex(void);
}

static bool g_angleModeActive = false;
static bool g_sendToActivated = false;

extern "C" {
    gpsLocation_t GPS_home = {};
    gpsSolutionData_t gpsSol = {};
    navigationPosControl_t posControl = {};
    uint32_t stateFlags = 0;
    uint32_t flightModeFlags = 0;
    uint32_t armingFlags = 0;
    navConfig_t navConfig_System = {};
    navConfig_t navConfig_Copy = {};

    float calculateDistance2(const fpVector2_t *startPos, const fpVector2_t *destinationPos)
    {
        return fast_fsqrtf(sq(destinationPos->x - startPos->x) + sq(destinationPos->y - startPos->y));
    }

    uint32_t calculateDistanceToDestination(const fpVector3_t *destinationPos)
    {
        const fpVector3_t *pos = &posControl.actualState.abs.pos;
        return (uint32_t)fast_fsqrtf(sq(destinationPos->x - pos->x) + sq(destinationPos->y - pos->y));
    }

    int32_t calculateBearingToDestination(const fpVector3_t *destinationPos)
    {
        (void)destinationPos;
        return 0;
    }

    void calculateFarAwayTarget(fpVector3_t *farAwayPos, int32_t bearing, int32_t distance)
    {
        farAwayPos->x = posControl.actualState.abs.pos.x + distance * cos_approx(CENTIDEGREES_TO_RADIANS(bearing));
        farAwayPos->y = posControl.actualState.abs.pos.y + distance * sin_approx(CENTIDEGREES_TO_RADIANS(bearing));
        farAwayPos->z = posControl.actualState.abs.pos.z;
    }

    bool geoConvertGeodeticToLocal(fpVector3_t *pos, const gpsOrigin_t *origin, const gpsLocation_t *llh, geoAltitudeConversionMode_e altConv)
    {
        (void)origin;
        (void)altConv;
        pos->x = (float)llh->lat;
        pos->y = (float)llh->lon;
        pos->z = 0.0f;
        return true;
    }

    float getEstimatedActualPosition(int axis)
    {
        return posControl.actualState.abs.pos.v[axis];
    }

    float getEstimatedActualVelocity(int axis)
    {
        return posControl.actualState.abs.vel.v[axis];
    }

    const navEstimatedPosVel_t *navGetCurrentActualPositionAndVelocity(void)
    {
        return &posControl.actualState.abs;
    }

    bool navigationPositionEstimateIsHealthy(void) { return true; }
    navigationFSMStateFlags_t navGetCurrentStateFlags(void) { return (navigationFSMStateFlags_t)0; }
    void setDesiredPosition(const fpVector3_t *, int32_t, navSetWaypointFlags_t) {}
    void activateSendTo(void) { g_sendToActivated = true; }
    void abortSendTo(void) {}
    void activateForcedPosHold(void) {}
    void abortForcedPosHold(void) {}
    void activateForcedRTH(void) {}
    void abortForcedRTH(void) {}
    void setTaskEnabled(cfTaskId_e, bool) {}
    bool IS_RC_MODE_ACTIVE(boxId_e mode) { return g_angleModeActive && mode == BOXANGLE; }
    int16_t rxGetChannelValue(unsigned) { return 1500; }
    timeMs_t millis(void) { return 1000; }
}

namespace {

class GeozoneBoundsTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&GPS_home, 0, sizeof(GPS_home));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&posControl, 0, sizeof(posControl));
        memset(&navConfig_System, 0, sizeof(navConfig_System));
        posControl.safehomeState.index = -1;
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        g_angleModeActive = false;
        g_sendToActivated = false;
        testGeozoneResetState();
    }

    // Build a 90-gon exclusive polygon centered at (0, 0), reinforced inside by
    // 12 concentric circular NFZs and blocked on +X by 3 overlapping barrier walls
    // so Dijkstra must walk around the 90-gon (> MAX_RTH_WAYPOINTS = 63 hops).
    void setupLongDetourPolygonMaze()
    {
        geoZoneConfigMutable()->copterFenceStopDistance = 30; // offset = 20 cm

        // Zone 0: 90-vertex clockwise convex exclusive polygon, R = 100000 cm
        // Adjacent edge midpoint radius: 100020 * cos(2 deg) = 99959 cm
        // Skipping 1 vertex midpoint:    100020 * cos(4 deg) = 99776 cm
        const uint8_t sides = 90;
        const double radius = 100000.0;
        geoZoneConfig_t *poly = geoZonesConfigMutable(0);
        poly->shape = GEOZONE_SHAPE_POLYGON;
        poly->type = GEOZONE_TYPE_EXCLUSIVE;
        poly->minAltitude = 0;
        poly->maxAltitude = 0; // unlimited height -> no fly-over path points
        poly->isSealevelRef = false;
        poly->fenceAction = GEOFENCE_ACTION_AVOID;
        poly->vertexCount = sides;

        for (uint8_t i = 0; i < sides; i++) {
            // Slight phase offset avoids exact dx == 0 symmetry pairs across the X axis
            const double angle = -2.0 * M_PI * (double)i / (double)sides - 0.00645;
            const int32_t vx = (int32_t)std::lround(radius * std::cos(angle));
            const int32_t vy = (int32_t)std::lround(radius * std::sin(angle));
            ASSERT_TRUE(geozoneSetVertex(0, i, vx, vy));
        }

        // Zones 1-12: concentric circular NFZs inside the 90-gon (2 vertices each = 24 vertices)
        // All radii are < 99959 so adjacent hops clear them, while multi-vertex chords hit many
        const int32_t innerRadii[12] = {
            99910, 99890, 99870, 99850, 99830, 99810,
            99790, 99700, 99500, 99000, 95000, 85000
        };
        for (uint8_t c = 0; c < 12; c++) {
            const uint8_t zIdx = 1 + c;
            geoZoneConfig_t *circ = geoZonesConfigMutable(zIdx);
            circ->shape = GEOZONE_SHAPE_CIRCULAR;
            circ->type = GEOZONE_TYPE_EXCLUSIVE;
            circ->minAltitude = 0;
            circ->maxAltitude = 0;
            circ->isSealevelRef = false;
            circ->fenceAction = GEOFENCE_ACTION_AVOID;
            circ->vertexCount = 2;
            ASSERT_TRUE(geozoneSetVertex(zIdx, 0, 0, 0));
            ASSERT_TRUE(geozoneSetVertex(zIdx, 1, innerRadii[c], 0));
        }

        // Zones 13-15: three overlapping 4-vertex exclusive barriers along +X (12 vertices)
        // Total vertices: 90 + 24 + 12 = 126 == MAX_VERTICES_IN_CONFIG.
        const int32_t wallY1[3] = { 500, 900, 1300 };
        const int32_t wallY2[3] = { 500, 30000, -25000 };
        for (uint8_t w = 0; w < 3; w++) {
            const uint8_t zIdx = 13 + w;
            geoZoneConfig_t *wall = geoZonesConfigMutable(zIdx);
            wall->shape = GEOZONE_SHAPE_POLYGON;
            wall->type = GEOZONE_TYPE_EXCLUSIVE;
            wall->minAltitude = 0;
            wall->maxAltitude = 0;
            wall->isSealevelRef = false;
            wall->fenceAction = GEOFENCE_ACTION_AVOID;
            wall->vertexCount = 4;

            ASSERT_TRUE(geozoneSetVertex(zIdx, 0, 0, wallY1[w]));
            ASSERT_TRUE(geozoneSetVertex(zIdx, 1, 1000000, wallY2[w] + 1000));
            ASSERT_TRUE(geozoneSetVertex(zIdx, 2, 1000000, wallY2[w] - 1000));
            ASSERT_TRUE(geozoneSetVertex(zIdx, 3, 0, -wallY1[w]));
        }

        testGeoZoneInit();
        ASSERT_EQ(16u, testGeozoneGetActiveCount());
        ASSERT_FALSE(geozoneIsConfigInvalid());

        // Prevent calcRthCourse() from shifting start away from nearest zone
        geozone.distanceVertToNearestZone = 100000;
    }
};

// Bug 16f.1: calcRthCourse() must not write past waypoints[maxWaypoints] when
// Dijkstra reconstructs a path longer than MAX_RTH_WAYPOINTS (63).
TEST_F(GeozoneBoundsTest, CalcRthCoursePathExceedingMaxWaypointsFailsSafelyWithoutOverflow)
{
    setupLongDetourPolygonMaze();

    const uint8_t maxRthWps = testGeozoneGetMaxRthWaypoints();
    ASSERT_EQ(63u, maxRthWps);

    // Start just North of the +X wall, target just South of the +X wall
    const fpVector3_t start = { .x = 100020.0f, .y = 4500.0f, .z = 5000.0f };
    fpVector3_t target = { .x = 100020.0f, .y = -4500.0f, .z = 5000.0f };

    // Confirm the maze truly yields a path with > MAX_RTH_WAYPOINTS hops when
    // given a buffer with larger capacity (so this test would definitely
    // overflow the real 63-entry rthWaypoints[] without the fix).
    std::vector<fpVector3_t> largeBuf(127);
    const int8_t fullHopCount = testCalcRthCourse(largeBuf.data(), (uint8_t)largeBuf.size(), &start, &target);
    ASSERT_GT(fullHopCount, (int8_t)maxRthWps)
        << "Test maze must produce more than MAX_RTH_WAYPOINTS hops";

    // Now test with exact MAX_RTH_WAYPOINTS capacity plus trailing canary bytes
    struct GuardedBuffer {
        fpVector3_t waypoints[63];
        uint8_t canary[64];
    };
    GuardedBuffer guarded;
    memset(guarded.waypoints, 0xA5, sizeof(guarded.waypoints));
    memset(guarded.canary, 0x5A, sizeof(guarded.canary));

    const int8_t limitedResult = testCalcRthCourse(guarded.waypoints, maxRthWps, &start, &target);
    EXPECT_EQ(-1, limitedResult);

    // Neither the canary nor the buffer should have been overwritten
    for (size_t i = 0; i < sizeof(guarded.canary); i++) {
        EXPECT_EQ(0x5Au, guarded.canary[i]) << "Canary corrupted at byte " << i;
    }

    // Also exercise the public RTH entry point (uses static rthWaypoints[63])
    posControl.actualState.abs.pos = start;
    posControl.rthState.homePosition.pos = target;
    EXPECT_EQ(-1, geozoneCheckForNFZAtCourse(true));
    EXPECT_FALSE(geozone.avoidInRTHInProgress);
}

// Sanity check: a multi-hop path that fits within MAX_RTH_WAYPOINTS still succeeds
TEST_F(GeozoneBoundsTest, CalcRthCourseShortPathWithinLimitSucceeds)
{
    setupLongDetourPolygonMaze();

    // Start at angle +3 deg, target at angle +30 deg (~10 hops around 120-gon)
    const double r = 100040.0;
    const fpVector3_t start = { .x = (float)(r * std::cos(3.0 * M_PI / 180.0)), .y = (float)(r * std::sin(3.0 * M_PI / 180.0)), .z = 5000.0f };
    fpVector3_t target = { .x = (float)(r * std::cos(30.0 * M_PI / 180.0)), .y = (float)(r * std::sin(30.0 * M_PI / 180.0)), .z = 5000.0f };

    fpVector3_t waypoints[63] = {};
    const int8_t wpCount = testCalcRthCourse(waypoints, 63, &start, &target);
    EXPECT_GT(wpCount, 1);
    EXPECT_LE(wpCount, 63);
}

// Bug 16f.2: performeFenceAction() previously sized zones[MAX_GEOZONES_IN_CONFIG] (63)
// instead of zones[MAX_GEOZONES] (64), causing a 1-pointer stack buffer overflow when
// 63 overlapping zones plus 1 SafeHome inclusive zone are all active.
TEST_F(GeozoneBoundsTest, PerformeFenceActionWith63ZonesPlusSafeHomeDoesNotOverflowStack)
{
    ENABLE_STATE(AIRPLANE);
    g_angleModeActive = true;
    navConfigMutable()->fw.loiter_radius = 5000;
    navConfigMutable()->general.safehome_max_distance = 50000;
    geoZoneConfigMutable()->nearestSafeHomeAsInclusivZone = true;
    geoZoneConfigMutable()->safeHomeFenceAction = GEOFENCE_ACTION_AVOID;
    geoZoneConfigMutable()->fenceDetectionDistance = 10000;
    geoZoneConfigMutable()->safeAltitudeDistance = 500;

    posControl.safehomeState.index = 0;
    posControl.safehomeState.nearestSafeHome = { .x = 0.0f, .y = 0.0f, .z = 0.0f };
    posControl.actualState.abs.pos = { .x = 0.0f, .y = 0.0f, .z = 5000.0f };

    // Configure all 63 circular inclusive zones overlapping the origin (63 * 2 = 126 vertices)
    for (uint8_t i = 0; i < MAX_GEOZONES_IN_CONFIG; i++) {
        geoZoneConfig_t *cfg = geoZonesConfigMutable(i);
        cfg->shape = GEOZONE_SHAPE_CIRCULAR;
        cfg->type = GEOZONE_TYPE_INCLUSIVE;
        // Put a higher floor on the last configured zone to verify step-altitude scan
        cfg->minAltitude = (i == MAX_GEOZONES_IN_CONFIG - 1) ? 8000 : 0;
        cfg->maxAltitude = 100000;
        cfg->isSealevelRef = false;
        cfg->fenceAction = GEOFENCE_ACTION_AVOID;
        cfg->vertexCount = 2;

        ASSERT_TRUE(geozoneSetVertex(i, 0, 0, 0));
        ASSERT_TRUE(geozoneSetVertex(i, 1, 50000, 0));
    }

    testGeoZoneInit();
    ASSERT_FALSE(geozoneIsConfigInvalid());
    ASSERT_EQ(testGeozoneGetMaxGeozones(), testGeozoneGetActiveCount()); // 63 + 1 SafeHome = 64

    // Intersection inside all 64 zones (63 configured + SafeHome)
    fpVector3_t intersection = { .x = 1000.0f, .y = 0.0f, .z = 5000.0f };

    // Under ASan this immediately triggers stack-buffer-overflow if zones[] has only 63 entries
    testPerformeFenceActionForActiveZone(0, &intersection);

    EXPECT_TRUE(g_sendToActivated);
    // Verify the 63rd configured zone (minAltitude 8000 > intersection.z 5000) triggered upward step
    EXPECT_FLOAT_EQ(8000.0f + geoZoneConfig()->safeAltitudeDistance * 2.0f, posControl.sendTo.targetPos.z);

    // Also verify getZonesForPos() defensively caps output at maxZones
    EXPECT_EQ(10u, testGetZonesForPosLimited(10, &intersection, true));
    EXPECT_EQ(64u, testGetZonesForPosLimited(64, &intersection, true));
}

// Bug 16f.3: geozoneAdvanceRthAvoidWaypoint() and geozoneGetCurrentRthAvoidWaypoint()
// must never advance rthWaypointIndex to rthWaypointCount (or >= MAX_RTH_WAYPOINTS)
// and read rthWaypoints[] out of bounds under ASan/UBSan.
TEST_F(GeozoneBoundsTest, RthAvoidWaypointAdvanceAndGetNeverReadOutOfBounds)
{
    const uint8_t maxRthWps = testGeozoneGetMaxRthWaypoints();
    ASSERT_EQ(63u, maxRthWps);

    // Fill all MAX_RTH_WAYPOINTS entries and advance well past the end
    testGeozoneSetRthWaypointsState(maxRthWps, 0);
    for (uint8_t step = 0; step < maxRthWps + 10; step++) {
        fpVector3_t *wp = geozoneGetCurrentRthAvoidWaypoint();
        ASSERT_NE(nullptr, wp);
        // Dereference under ASan to prove pointer is strictly within rthWaypoints[0..62]
        const uint8_t expectedIdx = (step < maxRthWps) ? step : (maxRthWps - 1);
        EXPECT_FLOAT_EQ((float)(expectedIdx + 1) * 10.0f, wp->x);
        EXPECT_FLOAT_EQ((float)(expectedIdx + 1) * 20.0f, wp->y);
        EXPECT_FLOAT_EQ((float)(expectedIdx + 1) * 30.0f, wp->z);
        EXPECT_EQ(step >= maxRthWps - 1, geoZoneIsLastRthWaypoint());
        geozoneAdvanceRthAvoidWaypoint();
    }
    EXPECT_EQ(maxRthWps - 1, testGeozoneGetRthWaypointIndex());

    // Direct defensive clamp test: rthWaypointIndex >= rthWaypointCount
    testGeozoneSetRthWaypointsState(3, 3);
    fpVector3_t *clampedSmall = geozoneGetCurrentRthAvoidWaypoint();
    EXPECT_FLOAT_EQ(30.0f, clampedSmall->x);
    EXPECT_TRUE(geoZoneIsLastRthWaypoint());

    // Direct defensive clamp test: rthWaypointIndex >= MAX_RTH_WAYPOINTS
    testGeozoneSetRthWaypointsState(maxRthWps, maxRthWps + 5);
    fpVector3_t *clampedMax = geozoneGetCurrentRthAvoidWaypoint();
    EXPECT_FLOAT_EQ((float)maxRthWps * 10.0f, clampedMax->x);
    EXPECT_TRUE(geoZoneIsLastRthWaypoint());

    // Empty waypoint list (rthWaypointCount == 0) must stay in bounds at index 0
    testGeozoneSetRthWaypointsState(0, 0);
    geozoneAdvanceRthAvoidWaypoint();
    EXPECT_EQ(0u, testGeozoneGetRthWaypointIndex());
    EXPECT_TRUE(geoZoneIsLastRthWaypoint());
    fpVector3_t *emptyWp = geozoneGetCurrentRthAvoidWaypoint();
    ASSERT_NE(nullptr, emptyWp);
    (void)emptyWp->x;
}

} // namespace
