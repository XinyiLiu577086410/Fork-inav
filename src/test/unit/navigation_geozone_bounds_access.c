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

// Test-only access shim for navigation_geozone_bounds_unittest.cc.
// Includes the real navigation_geozone.c so unit tests can directly exercise
// calcRthCourse(), performeFenceAction(), and geoZoneInit() under ASan/UBSan.

#include "navigation/navigation_geozone.c"

void testGeozoneResetState(void)
{
    isInitalised = false;
    currentZoneCount = 0;
    isAtLeastOneInclusiveZoneActive = false;
    activeGeoZonesCount = 0;
    actionState = GEOZONE_ACTION_STATE_NONE;
    actionStartTime = 0;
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
    memset(rthWaypoints, 0, sizeof(rthWaypoints));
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

uint8_t testGeozoneGetMaxRthWaypoints(void)
{
    return MAX_RTH_WAYPOINTS;
}

uint8_t testGeozoneGetMaxGeozones(void)
{
    return MAX_GEOZONES;
}

int8_t testCalcRthCourse(fpVector3_t *waypoints, uint8_t maxWaypoints, const fpVector3_t *point, fpVector3_t *target)
{
    return calcRthCourse(waypoints, maxWaypoints, point, target);
}

void testPerformeFenceActionForActiveZone(uint8_t zoneIdx, fpVector3_t *intersection)
{
    performeFenceAction(&activeGeoZones[zoneIdx], intersection);
}

uint8_t testGetZonesForPosLimited(uint8_t maxZones, const fpVector3_t *pos, bool ignoreAltitude)
{
    geoZoneRuntimeConfig_t *zones[MAX_GEOZONES];
    return getZonesForPos(zones, maxZones, pos, ignoreAltitude);
}

int testGeozoneGetActionState(void)
{
    return (int)actionState;
}

void testGeozoneSetRthWaypointsState(uint8_t count, uint8_t index)
{
    rthWaypointCount = count;
    rthWaypointIndex = index;
    const uint8_t initCount = MIN(count, (uint8_t)ARRAYLEN(rthWaypoints));
    for (uint8_t i = 0; i < initCount; i++) {
        rthWaypoints[i].x = (float)(i + 1) * 10.0f;
        rthWaypoints[i].y = (float)(i + 1) * 20.0f;
        rthWaypoints[i].z = (float)(i + 1) * 30.0f;
    }
}

uint8_t testGeozoneGetRthWaypointIndex(void)
{
    return rthWaypointIndex;
}
