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

// Test-only access shim exposing file-static FSM handlers in navigation/navigation.c.

#include "navigation/navigation.c"

navigationFSMEvent_t testNavOnEnteringWaypointInProgress(navigationFSMState_t previousState)
{
    return navOnEnteringState_NAV_STATE_WAYPOINT_IN_PROGRESS(previousState);
}

#ifdef USE_FW_AUTOLAND
navigationFSMEvent_t testNavOnEnteringFwLandingApproach(navigationFSMState_t previousState)
{
    return navOnEnteringState_NAV_STATE_FW_LANDING_APPROACH(previousState);
}
#endif
