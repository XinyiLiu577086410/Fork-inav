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

// Test-only access shim for navigation_geozone_math_unittest.cc.
// Includes the real navigation_geozone.c so unit tests can directly exercise
// file-static geometry and init helpers without altering production linkage.

#include "navigation/navigation_geozone.c"

void testGeozoneResetState(void)
{
    isInitalised = false;
    currentZoneCount = 0;
    isAtLeastOneInclusiveZoneActive = false;
    activeGeoZonesCount = 0;
    actionState = GEOZONE_ACTION_STATE_NONE;
    nearestHorZone = NULL;
    nearestInclusiveZone = NULL;
    geozoneIsEnabled = false;
    configIsInvalid = false;
    rthWaypointIndex = 0;
    rthWaypointCount = 0;
    aboveOrUnderZone = false;
    noZoneRTH = false;
    lockRTZ = false;
    memset(&geozone, 0, sizeof(geozone));
    memset(activeGeoZones, 0, sizeof(activeGeoZones));
    memset(verticesLocal, 0, sizeof(verticesLocal));
    pgResetFn_geoZonesConfig(geoZonesConfig_SystemArray);
    pgResetFn_geoZoneVertices(geoZoneVertices_SystemArray);
    geoZoneConfig_System = pgResetTemplate_geoZoneConfig;
}

void testGeoZoneInit(void)
{
    geoZoneInit();
    isInitalised = true;
}

uint8_t testGeozoneGetActiveCount(void)
{
    return activeGeoZonesCount;
}

int32_t testGeozoneGetActiveMaxAlt(uint8_t idx)
{
    return activeGeoZones[idx].config.maxAltitude;
}

int32_t testGeozoneGetActiveMinAlt(uint8_t idx)
{
    return activeGeoZones[idx].config.minAltitude;
}

bool testGeozoneGetActiveIsInfZone(uint8_t idx)
{
    return activeGeoZones[idx].isInfZone;
}

bool testGeozoneIsPosInActiveZone(uint8_t idx, const fpVector3_t *pos, bool ignoreAltitude)
{
    return isInGeozone(&activeGeoZones[idx], pos, ignoreAltitude);
}

bool testCalcLineCircleIntersection(fpVector2_t *intersection1, fpVector2_t *intersection2, const fpVector2_t *startPos, const fpVector2_t *endPos, const fpVector2_t *circleCenter, const float radius)
{
    return calcLineCircleIntersection(intersection1, intersection2, startPos, endPos, circleCenter, radius);
}

bool testCalcLineCylinderIntersection(fpVector3_t *intersection, float *distance, const fpVector3_t *startPos, const fpVector3_t *endPos, const fpVector3_t *circleCenter, const float radius, const float height, const bool inside)
{
    return calcLineCylinderIntersection(intersection, distance, startPos, endPos, circleCenter, radius, height, inside);
}

bool testCalcIntersectionLinePlane(fpVector3_t *result, const fpVector3_t *lineVector, const fpVector3_t *linePoint, const fpVector3_t *planeNormal, const fpVector3_t *planePoint)
{
    return calcIntersectionLinePlane(result, lineVector, linePoint, planeNormal, planePoint);
}

bool testGeozoneGetActiveEnable(uint8_t idx)
{
    return activeGeoZones[idx].enable;
}

bool testCheckPathPointOrSetAlt(fpVector3_t *pos)
{
    return checkPathPointOrSetAlt(pos);
}

int8_t testCalcRthCourse(fpVector3_t *waypoints, const fpVector3_t *point, fpVector3_t *target)
{
    return calcRthCourse(waypoints, point, target);
}

void testGenerateOffsetPolygon(fpVector2_t *verticesNew, fpVector2_t *verticesOld, const uint8_t numVertices, const float offset)
{
    generateOffsetPolygon(verticesNew, verticesOld, numVertices, offset);
}
