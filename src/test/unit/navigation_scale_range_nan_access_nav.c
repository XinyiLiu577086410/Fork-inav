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

#include "navigation/navigation.c"

navigationFSMEvent_t testNavOnEnteringRthLanding(navigationFSMState_t previousState)
{
    return navOnEnteringState_NAV_STATE_RTH_LANDING(previousState);
}
