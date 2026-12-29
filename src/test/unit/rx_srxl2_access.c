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

// Test-only access shim for rx_sumd_srxl2_bounds_unittest.cc.
// Includes the real rx/srxl2.c translation unit so processBufferPtr and
// srxl2Process() can be exercised directly under ASan/UBSan.

typedef struct USART_TypeDef_s USART_TypeDef;

#include "rx/srxl2.c"

void testSrxl2Reset(void)
{
    memset(readBuffer, 0, sizeof(readBuffer));
    readBufferPtr = &readBuffer[0];
    processBufferPtr = &readBuffer[1];
    readBufferIdx = 0;
    transmittingTelemetry = false;
    memset(writeBuffer, 0, sizeof(writeBuffer));
    writeBufferIdx = 0;
    unitId = 0;
    baudRate = 0;
    state = ListenForActivity;
    timeoutTimestamp = 0;
    fullTimeoutTimestamp = 0;
    lastValidPacketTimestamp = 0;
    lastReceiveTimestamp = 0;
    lastIdleTimestamp = 0;
    busMasterDeviceId = 0xFF;
    telemetryRequested = false;
    globalResult = 0;
    serialPort = NULL;
}

uint8_t testSrxl2ProcessRaw(const uint8_t *data, unsigned len, rxRuntimeConfig_t *rxRuntimeConfig)
{
    memset(processBufferPtr->packet.raw, 0xA5, sizeof(processBufferPtr->packet.raw));
    if (len > 0 && data != NULL) {
        const unsigned copyLen = len <= sizeof(processBufferPtr->packet.raw) ? len : (unsigned)sizeof(processBufferPtr->packet.raw);
        memcpy(processBufferPtr->packet.raw, data, copyLen);
    }
    processBufferPtr->len = len;
    globalResult = RX_FRAME_PENDING;
    srxl2Process(rxRuntimeConfig);
    return globalResult;
}

Srxl2State testSrxl2GetState(void)
{
    return state;
}
