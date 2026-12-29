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

extern "C" {
    #include <stdbool.h>
    #include <stdint.h>
    #include <string.h>
    #include <limits.h>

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
    int32_t testGeozoneGetActiveMaxAlt(uint8_t idx);
    int32_t testGeozoneGetActiveMinAlt(uint8_t idx);
    bool testGeozoneGetActiveIsInfZone(uint8_t idx);
    bool testGeozoneIsPosInActiveZone(uint8_t idx, const fpVector3_t *pos, bool ignoreAltitude);
    bool testCalcLineCircleIntersection(fpVector2_t *intersection1, fpVector2_t *intersection2, const fpVector2_t *startPos, const fpVector2_t *endPos, const fpVector2_t *circleCenter, const float radius);
    bool testCalcLineCylinderIntersection(fpVector3_t *intersection, float *distance, const fpVector3_t *startPos, const fpVector3_t *endPos, const fpVector3_t *circleCenter, const float radius, const float height, const bool inside);
    bool testCalcIntersectionLinePlane(fpVector3_t *result, const fpVector3_t *lineVector, const fpVector3_t *linePoint, const fpVector3_t *planeNormal, const fpVector3_t *planePoint);
    bool testGeozoneGetActiveEnable(uint8_t idx);
    bool testCheckPathPointOrSetAlt(fpVector3_t *pos);
    int8_t testCalcRthCourse(fpVector3_t *waypoints, const fpVector3_t *point, fpVector3_t *target);
    void testGenerateOffsetPolygon(fpVector2_t *verticesNew, fpVector2_t *verticesOld, const uint8_t numVertices, const float offset);
}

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
        // Simple linear mapping for unit tests (1 unit = 1 cm)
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
    void activateSendTo(void) {}
    void abortSendTo(void) {}
    void activateForcedPosHold(void) {}
    void abortForcedPosHold(void) {}
    void activateForcedRTH(void) {}
    void abortForcedRTH(void) {}
    void setTaskEnabled(cfTaskId_e, bool) {}
    bool IS_RC_MODE_ACTIVE(boxId_e) { return false; }
    int16_t rxGetChannelValue(unsigned) { return 1500; }
    timeMs_t millis(void) { return 0; }
}

namespace {

class GeozoneMathTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        memset(&GPS_home, 0, sizeof(GPS_home));
        memset(&gpsSol, 0, sizeof(gpsSol));
        memset(&posControl, 0, sizeof(posControl));
        posControl.safehomeState.index = -1;
        stateFlags = 0;
        flightModeFlags = 0;
        armingFlags = 0;
        testGeozoneResetState();
    }

    void configureCircularZone(uint8_t idx, uint8_t type, int32_t minAlt, int32_t maxAlt, bool isSealevelRef, int32_t centerX, int32_t centerY, int32_t radius)
    {
        geoZoneConfig_t *cfg = geoZonesConfigMutable(idx);
        cfg->shape = GEOZONE_SHAPE_CIRCULAR;
        cfg->type = type;
        cfg->minAltitude = minAlt;
        cfg->maxAltitude = maxAlt;
        cfg->isSealevelRef = isSealevelRef;
        cfg->fenceAction = GEOFENCE_ACTION_AVOID;
        cfg->vertexCount = 2;

        ASSERT_TRUE(geozoneSetVertex(idx, 0, centerX, centerY));
        ASSERT_TRUE(geozoneSetVertex(idx, 1, radius, 0));
    }
};

// Bug 1a: maxAltitude == 0 (unlimited) + isSealevelRef with negative GPS_home.alt
// previously caused signed overflow (INT32_MAX - negative -> large negative)
TEST_F(GeozoneMathTest, GeoZoneInitUnlimitedMaxAltWithNegativeHomeAltDoesNotOverflow)
{
    GPS_home.alt = -500; // -5 m AMSL (below sea level / GPS jitter)
    configureCircularZone(0, GEOZONE_TYPE_EXCLUSIVE, 0, 0, true, 0, 0, 5000);

    testGeoZoneInit();

    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_EQ(INT32_MAX, testGeozoneGetActiveMaxAlt(0));
    EXPECT_EQ(0, testGeozoneGetActiveMinAlt(0));
    EXPECT_TRUE(testGeozoneGetActiveIsInfZone(0));

    // A point inside the NFZ at 100 m AGL must still be detected as inside
    const fpVector3_t insidePos = { .x = 0.0f, .y = 0.0f, .z = 10000.0f };
    EXPECT_TRUE(testGeozoneIsPosInActiveZone(0, &insidePos, false));
}

// Bug 1b: maxAltitude == 0 (unlimited) + isSealevelRef with positive GPS_home.alt
// must remain INT32_MAX and keep isInfZone == true
TEST_F(GeozoneMathTest, GeoZoneInitUnlimitedMaxAltWithPositiveHomeAltStaysUnlimited)
{
    GPS_home.alt = 15000; // 150 m AMSL
    configureCircularZone(0, GEOZONE_TYPE_INCLUSIVE, 0, 0, true, 0, 0, 10000);

    testGeoZoneInit();

    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_EQ(INT32_MAX, testGeozoneGetActiveMaxAlt(0));
    EXPECT_EQ(0, testGeozoneGetActiveMinAlt(0));
    EXPECT_TRUE(testGeozoneGetActiveIsInfZone(0));
}

// Bug 1c: finite sea-level maxAltitude == GPS_home.alt becomes 0 AGL, NOT INT32_MAX
TEST_F(GeozoneMathTest, GeoZoneInitFiniteSealevelAltEqualToHomeAltBecomesZeroNotUnlimited)
{
    GPS_home.alt = 10000;
    configureCircularZone(0, GEOZONE_TYPE_EXCLUSIVE, 5000, 10000, true, 0, 0, 5000);

    testGeoZoneInit();

    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_EQ(0, testGeozoneGetActiveMaxAlt(0));
    EXPECT_EQ(-5000, testGeozoneGetActiveMinAlt(0));
    EXPECT_FALSE(testGeozoneGetActiveIsInfZone(0));
}

// Bug 1d: extreme finite altitudes saturate without signed overflow UB
TEST_F(GeozoneMathTest, GeoZoneInitFiniteSealevelAltSaturatesWithoutOverflow)
{
    GPS_home.alt = -10000;
    configureCircularZone(0, GEOZONE_TYPE_EXCLUSIVE, 1000, INT32_MAX - 100, true, 0, 0, 5000);

    testGeoZoneInit();

    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_EQ(INT32_MAX - 1, testGeozoneGetActiveMaxAlt(0));
    EXPECT_EQ(11000, testGeozoneGetActiveMinAlt(0));
    EXPECT_FALSE(testGeozoneGetActiveIsInfZone(0));
}

// Bug 2a: calcLineCircleIntersection due East (dx == 0, dy > 0) and due West (dx == 0, dy < 0)
TEST_F(GeozoneMathTest, CalcLineCircleIntersectionDueEastAndDueWest)
{
    const fpVector2_t center = { .x = 300.0f, .y = 5000.0f };
    const float radius = 500.0f;

    // Due East: x constant (dx == 0), y increasing
    const fpVector2_t startEast = { .x = 0.0f, .y = 1000.0f };
    const fpVector2_t endEast = { .x = 0.0f, .y = 2000.0f };
    fpVector2_t i1 = {}, i2 = {};
    ASSERT_TRUE(testCalcLineCircleIntersection(&i1, &i2, &startEast, &endEast, &center, radius));
    // Line x = 0 intersects circle (300, 5000), r = 500 at (0, 4600) and (0, 5400)
    EXPECT_TRUE(std::isfinite(i1.x) && std::isfinite(i1.y));
    EXPECT_TRUE(std::isfinite(i2.x) && std::isfinite(i2.y));
    EXPECT_NEAR(0.0f, i1.x, 1e-2f);
    EXPECT_NEAR(0.0f, i2.x, 1e-2f);
    const float yLow = std::min(i1.y, i2.y);
    const float yHigh = std::max(i1.y, i2.y);
    EXPECT_NEAR(4600.0f, yLow, 1e-1f);
    EXPECT_NEAR(5400.0f, yHigh, 1e-1f);

    // Due West: x constant (dx == 0), y decreasing
    const fpVector2_t startWest = { .x = 0.0f, .y = 9000.0f };
    const fpVector2_t endWest = { .x = 0.0f, .y = 8000.0f };
    ASSERT_TRUE(testCalcLineCircleIntersection(&i1, &i2, &startWest, &endWest, &center, radius));
    EXPECT_NEAR(0.0f, i1.x, 1e-2f);
    EXPECT_NEAR(0.0f, i2.x, 1e-2f);
    EXPECT_NEAR(4600.0f, std::min(i1.y, i2.y), 1e-1f);
    EXPECT_NEAR(5400.0f, std::max(i1.y, i2.y), 1e-1f);
}

// Bug 2b: calcLineCylinderIntersection detects circular fence when flying due East (dx == 0)
TEST_F(GeozoneMathTest, CalcLineCylinderIntersectionFlyingDueEast)
{
    const fpVector3_t start = { .x = 0.0f, .y = 0.0f, .z = 5000.0f };
    const fpVector3_t end = { .x = 0.0f, .y = 10000.0f, .z = 5000.0f };
    const fpVector3_t center = { .x = 0.0f, .y = 5000.0f, .z = 0.0f };
    fpVector3_t intersection = {};
    float distance = 0.0f;

    ASSERT_TRUE(testCalcLineCylinderIntersection(&intersection, &distance, &start, &end, &center, 1000.0f, 10000.0f, false));
    EXPECT_NEAR(0.0f, intersection.x, 1.0f);
    EXPECT_NEAR(4000.0f, intersection.y, 1.0f);
    EXPECT_NEAR(5000.0f, intersection.z, 1.0f);
    EXPECT_NEAR(4000.0f, distance, 1.0f);
}

// Bug 2c: diagonal, non-intersecting, and degenerate lines
TEST_F(GeozoneMathTest, CalcLineCircleIntersectionDiagonalAndEdgeCases)
{
    const fpVector2_t center = { .x = 1000.0f, .y = 1000.0f };
    fpVector2_t i1 = {}, i2 = {};

    // Diagonal through center
    const fpVector2_t dStart = { .x = 0.0f, .y = 0.0f };
    const fpVector2_t dEnd = { .x = 2000.0f, .y = 2000.0f };
    ASSERT_TRUE(testCalcLineCircleIntersection(&i1, &i2, &dStart, &dEnd, &center, 500.0f));
    const float offset = 500.0f / std::sqrt(2.0f);
    EXPECT_NEAR(1000.0f - offset, std::min(i1.x, i2.x), 1e-1f);
    EXPECT_NEAR(1000.0f + offset, std::max(i1.x, i2.x), 1e-1f);
    EXPECT_NEAR(1000.0f - offset, std::min(i1.y, i2.y), 1e-1f);
    EXPECT_NEAR(1000.0f + offset, std::max(i1.y, i2.y), 1e-1f);

    // Line misses circle
    const fpVector2_t missStart = { .x = 0.0f, .y = 0.0f };
    const fpVector2_t missEnd = { .x = 0.0f, .y = 1000.0f };
    EXPECT_FALSE(testCalcLineCircleIntersection(&i1, &i2, &missStart, &missEnd, &center, 500.0f));

    // Degenerate zero-length segment (dx == 0 && dy == 0)
    EXPECT_FALSE(testCalcLineCircleIntersection(&i1, &i2, &center, &center, &center, 500.0f));
}

// Bug 3a: calcIntersectionLinePlane when linePoint->z == 0 (at home altitude) climbing through horizontal cap
TEST_F(GeozoneMathTest, CalcIntersectionLinePlaneAtHomeAltitudeClimbing)
{
    const fpVector3_t linePoint = { .x = 100.0f, .y = 200.0f, .z = 0.0f };
    const fpVector3_t lineVector = { .x = 100.0f, .y = 0.0f, .z = 50.0f };
    const fpVector3_t planeNormal = { .x = 0.0f, .y = 0.0f, .z = 1.0f };
    const fpVector3_t planePoint = { .x = 0.0f, .y = 0.0f, .z = 500.0f };
    fpVector3_t result = {};

    ASSERT_TRUE(testCalcIntersectionLinePlane(&result, &lineVector, &linePoint, &planeNormal, &planePoint));
    // t = (500 - 0) / 50 = 10 -> (100 + 1000, 200, 500)
    EXPECT_NEAR(1100.0f, result.x, 1e-3f);
    EXPECT_NEAR(200.0f, result.y, 1e-3f);
    EXPECT_NEAR(500.0f, result.z, 1e-3f);
}

// Bug 3b: calcIntersectionLinePlane in level flight (lineVector parallel to horizontal plane)
// previously divided by p3 == 0 producing Inf/NaN
TEST_F(GeozoneMathTest, CalcIntersectionLinePlaneLevelFlightReturnsFalseWithoutNaN)
{
    const fpVector3_t linePoint = { .x = 100.0f, .y = 200.0f, .z = 300.0f };
    const fpVector3_t lineVector = { .x = 1000.0f, .y = 500.0f, .z = 0.0f };
    const fpVector3_t planeNormal = { .x = 0.0f, .y = 0.0f, .z = 1.0f };
    const fpVector3_t planePoint = { .x = 0.0f, .y = 0.0f, .z = 500.0f };
    fpVector3_t result = { .x = 1.0f, .y = 2.0f, .z = 3.0f };

    EXPECT_FALSE(testCalcIntersectionLinePlane(&result, &lineVector, &linePoint, &planeNormal, &planePoint));
    EXPECT_TRUE(std::isfinite(result.x) && std::isfinite(result.y) && std::isfinite(result.z));
}

// Bug 4a: Exclusive zone with minAltitude > 0 and maxAltitude == 0 (unlimited -> INT32_MAX)
// has isInfZone == false; checkPathPointOrSetAlt() and calcRthCourse() must not overflow INT32_MAX + 2*safeAlt
TEST_F(GeozoneMathTest, UnlimitedCeilingWithMinAltDoesNotOverflowInPathAndRthCourse)
{
    // Exclusive circle centered at (5000, 0), radius 2000, minAlt = 2000 (20m), maxAlt = 0 (unlimited)
    configureCircularZone(0, GEOZONE_TYPE_EXCLUSIVE, 2000, 0, false, 5000, 0, 2000);
    posControl.actualState.abs.pos = { .x = 0.0f, .y = 0.0f, .z = 5000.0f };

    testGeoZoneInit();
    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_EQ(INT32_MAX, testGeozoneGetActiveMaxAlt(0));
    EXPECT_FALSE(testGeozoneGetActiveIsInfZone(0));

    // Inside the exclusive zone at 50m AGL, below minAlt=20m is blocked if minAlt - 2*safeAlt < 0 or allowed:
    // Use minAlt = 500 and safeAltitudeDistance = 1000 so min = -1500 (outside/green) or set another zone to force checking maxAlt branch
    geoZoneConfigMutable()->safeAltitudeDistance = 1000;
    // Also add an overlapping exclusive zone covering alt <= 1000 so minAlt branch is not green and maxAlt branch is evaluated
    configureCircularZone(1, GEOZONE_TYPE_EXCLUSIVE, -5000, 3000, false, 5000, 0, 2000);
    testGeoZoneInit();
    ASSERT_EQ(2u, testGeozoneGetActiveCount());

    fpVector3_t pos = { .x = 5000.0f, .y = 0.0f, .z = 5000.0f };
    // Must not trigger signed integer overflow UB and must not accept an overflowed negative altitude
    EXPECT_FALSE(testCheckPathPointOrSetAlt(&pos));

    // Exercise calcRthCourse() across the unlimited-ceiling zone with minAltitude > 0
    fpVector3_t waypoints[MAX_VERTICES_IN_CONFIG] = {};
    const fpVector3_t start = { .x = 0.0f, .y = 0.0f, .z = 5000.0f };
    fpVector3_t target = { .x = 10000.0f, .y = 0.0f, .z = 5000.0f };
    int8_t wpCount = testCalcRthCourse(waypoints, &start, &target);
    EXPECT_GE(wpCount, -1);
}

// Bug 4b: Craft horizontally inside an inclusive circular zone but outside its altitude bounds
// must not underflow (dist - radius) to ~4e9 and disable the inclusive zone in geoZoneInit()
TEST_F(GeozoneMathTest, GeoZoneInitHorizontallyInsideInclusiveCircleOutsideAltDoesNotUnderflow)
{
    // Inclusive circle centered at (0, 0), radius 5000, altitude band [1000, 10000]
    configureCircularZone(0, GEOZONE_TYPE_INCLUSIVE, 1000, 10000, false, 0, 0, 5000);
    // Craft is horizontally inside the circle (dist = 100 < 5000) but on the ground (z = 0 < minAlt)
    posControl.actualState.abs.pos = { .x = 100.0f, .y = 0.0f, .z = 0.0f };

    testGeoZoneInit();

    ASSERT_EQ(1u, testGeozoneGetActiveCount());
    EXPECT_TRUE(testGeozoneGetActiveEnable(0));
}

// Bug 4c: generateOffsetPolygon() with collinear consecutive edges must initialize all vertices safely
TEST_F(GeozoneMathTest, GenerateOffsetPolygonCollinearEdgesInitializesSafely)
{
    // Square with an extra collinear midpoint vertex along the bottom edge
    fpVector2_t poly[5] = {
        { .x = 0.0f, .y = 0.0f },
        { .x = 500.0f, .y = 0.0f }, // collinear between (0,0) and (1000,0)
        { .x = 1000.0f, .y = 0.0f },
        { .x = 1000.0f, .y = 1000.0f },
        { .x = 0.0f, .y = 1000.0f },
    };

    // Pre-fill output with NaN sentinels to catch any uninitialized writes
    fpVector2_t out[5];
    for (int i = 0; i < 5; i++) {
        out[i].x = NAN;
        out[i].y = NAN;
    }

    testGenerateOffsetPolygon(out, poly, 5, 100.0f);

    for (int i = 0; i < 5; i++) {
        EXPECT_TRUE(std::isfinite(out[i].x)) << "vertex " << i;
        EXPECT_TRUE(std::isfinite(out[i].y)) << "vertex " << i;
    }
    // Collinear midpoint vertex (500, 0) offset by +100 along left normal of +x edge -> (500, 100)
    EXPECT_NEAR(500.0f, out[1].x, 1e-2f);
    EXPECT_NEAR(100.0f, out[1].y, 1e-2f);
}

// Bug 4d: geozoneResetVertices() with single vertex when vertexCount is already 0 must not underflow to 255
TEST_F(GeozoneMathTest, GeozoneResetVerticesDoesNotUnderflowZeroVertexCount)
{
    geoZoneConfig_t *cfg = geoZonesConfigMutable(0);
    cfg->shape = GEOZONE_SHAPE_POLYGON;
    cfg->type = GEOZONE_TYPE_EXCLUSIVE;
    cfg->vertexCount = 0; // Desynced / already zero

    // Place a vertex entry belonging to zone 0, idx 0
    ASSERT_TRUE(geozoneSetVertex(0, 0, 1000, 2000));
    ASSERT_EQ(0u, geoZonesConfig(0)->vertexCount);

    geozoneResetVertices(0, 0);

    EXPECT_EQ(0u, geoZonesConfig(0)->vertexCount);
}

} // namespace
