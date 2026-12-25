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

// Test-only access shim for esc_sensor_unittest.cc: escSensorDecodeFrame() and
// the frame-status / state enums are file-static in sensors/esc_sensor.c, so
// include the real implementation here and expose thin test accessors.

#include <string.h>

#include "sensors/esc_sensor.c"

void testEscSensorResetState(void)
{
    escSensorPort = NULL;
    escSensorState = ESC_SENSOR_WAIT_STARTUP;
    escTriggerTimeMs = 0;
    escSensorMotor = 0;
    bufferPosition = 0;
    memset(telemetryBuffer, 0, sizeof(telemetryBuffer));
    memset(escSensorData, 0, sizeof(escSensorData));
    memset(&escSensorDataCombined, 0, sizeof(escSensorDataCombined));
    escSensorDataNeedsUpdate = false;
}

void testEscSensorResetBufferPosition(void)
{
    bufferPosition = 0;
}

int testEscSensorDecodeFrame(void)
{
    return (int)escSensorDecodeFrame();
}

int testEscSensorGetState(void)
{
    return (int)escSensorState;
}

int testEscSensorGetCurrentMotor(void)
{
    return escSensorMotor;
}
