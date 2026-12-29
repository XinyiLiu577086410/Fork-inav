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

// Test-only access shim exposing file-static braking boost path in navigation/navigation_multicopter.c.

#include "navigation/navigation_multicopter.c"

void testResetMcAccelControllerState(float breakingBoostFactor)
{
    memset(&multicopterPosXyCoefficients, 0, sizeof(multicopterPosXyCoefficients));
    multicopterPosXyCoefficients.breakingBoostFactor = breakingBoostFactor;
    multicopterPosXyCoefficients.dTermAttenuationStart = 0.2f;
    multicopterPosXyCoefficients.dTermAttenuationEnd = 0.8f;
    lastAccelTargetX = 0.0f;
    lastAccelTargetY = 0.0f;
}

void testUpdatePositionAccelControllerMC(timeDelta_t deltaMicros, float maxAccelLimit, float maxSpeed)
{
    updatePositionAccelController_MC(deltaMicros, maxAccelLimit, maxSpeed);
}

void testGetLastMcAccelTargets(float *outX, float *outY)
{
    *outX = lastAccelTargetX;
    *outY = lastAccelTargetY;
}
