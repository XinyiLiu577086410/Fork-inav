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

// Test-only access shim for pid_autotune_fw_angle_unittest.cc: tuneCurrent[] is
// file-static in flight/pid_autotune.c, so include the real implementation here
// and expose read-only accessors for regression assertions.

#include "flight/pid_autotune.c"

uint32_t testAutotuneGetUpdateCount(flight_dynamics_index_t axis)
{
    return tuneCurrent[axis].updateCount;
}

float testAutotuneGetAbsDesiredRateAccum(flight_dynamics_index_t axis)
{
    return tuneCurrent[axis].absDesiredRateAccum;
}

float testAutotuneGetAbsReachedRateAccum(flight_dynamics_index_t axis)
{
    return tuneCurrent[axis].absReachedRateAccum;
}

float testAutotuneGetAbsPidOutputAccum(flight_dynamics_index_t axis)
{
    return tuneCurrent[axis].absPidOutputAccum;
}
