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

// Test-only access shim for navigation_fw_autoland_approach_unittest.cc:
// navOnEnteringState_NAV_STATE_RTH_LANDING() is file-static in
// navigation/navigation.c, so we #include navigation.c here and expose a thin
// C entry point to drive the real production state handler under ASan/UBSan.

#include "navigation/navigation.c"

navigationFSMEvent_t testNavRthLanding(navigationFSMState_t previousState)
{
    return navOnEnteringState_NAV_STATE_RTH_LANDING(previousState);
}
