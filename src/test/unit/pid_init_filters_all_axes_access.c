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

// Test-only access shim for pid_init_filters_all_axes_unittest.cc.
// pidState[] is file-static in flight/pid.c, so #include the real pid.c here
// and expose thin read/apply helpers for its per-axis filter states.

#include <string.h>

#include "flight/pid.c"

void testPidResetState(void)
{
    memset(pidState, 0, sizeof(pidState));
}

float testPidGetPtermLpfRC(int axis)
{
    return pidState[axis].ptermLpfState.RC;
}

float testPidGetAngleFilterRC(int axis)
{
    return pidState[axis].angleFilterState.RC;
}

float testPidGetDBoostLpfRC(int axis)
{
    return pidState[axis].dBoostLpf.RC;
}

float testPidGetDBoostLpfHz(void)
{
    return D_BOOST_LPF_HZ;
}

float testPidApplyPtermFilter(int axis, float input, float dT)
{
    return pidState[axis].ptermFilterApplyFn(&pidState[axis].ptermLpfState, input, dT);
}

float testPidApplyAngleFilter(int axis, float input, float dT)
{
    return pt1FilterApply3(&pidState[axis].angleFilterState, input, dT);
}
