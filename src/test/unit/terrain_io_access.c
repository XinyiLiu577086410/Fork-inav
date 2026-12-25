/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
 * A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

// Test-only access shim for terrain_io_unittest.cc.
// terrainIoState is file-static in terrain/terrain_io.c, so the real,
// unmodified terrain_io.c is #included here and the helpers below expose the
// state machine for deterministic testing.

#include <string.h>

#include "terrain/terrain_io.c"

void testTerrainIoReset(void)
{
    memset(&terrainIoState, 0, sizeof(terrainIoState));
}

const terrainIoState_t *testTerrainIoGetState(void)
{
    return &terrainIoState;
}
