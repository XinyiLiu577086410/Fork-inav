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

// Test-only access shim for navigation_wp_jump_unittest.cc:
// navOnEnteringState_NAV_STATE_WAYPOINT_PRE_ACTION() and getLocalPosNextWaypoint()
// are file-static in navigation/navigation.c, so we #include navigation.c here
// and expose thin C entry points for the unit test.

#include "navigation/navigation.c"

navigationFSMEvent_t testNavWaypointPreAction(navigationFSMState_t previousState)
{
    return navOnEnteringState_NAV_STATE_WAYPOINT_PRE_ACTION(previousState);
}

bool testNavGetLocalPosNextWaypoint(fpVector3_t *nextWpPos)
{
    return getLocalPosNextWaypoint(nextWpPos);
}
