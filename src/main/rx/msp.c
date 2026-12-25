/*
 * This file is part of Cleanflight.
 *
 * Cleanflight is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Cleanflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with Cleanflight.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "platform.h"

#ifdef USE_RX_MSP

#include "build/build_config.h"

#include "common/streambuf.h"
#include "common/string_light.h"
#include "common/utils.h"

#include "rx/rx.h"
#include "rx/msp.h"

typedef struct PACKED {
    uint8_t  sublinkID;
    uint16_t uplinkTXPower;
    uint16_t downlinkTXPower;
    uint8_t  band[4];
    uint8_t  mode[6];
} mspSetMspRcInfo_t;
STATIC_ASSERT(sizeof(mspSetMspRcInfo_t) == 15, mspSetMspRcInfo_t_size);

static uint16_t mspFrame[MAX_SUPPORTED_RC_CHANNEL_COUNT];
static bool rxMspFrameDone = false;
static uint8_t mspLastChannelCount = 0;

static uint16_t rxMspReadRawRC(const rxRuntimeConfig_t *rxRuntimeConfigPtr, uint8_t chan)
{
    UNUSED(rxRuntimeConfigPtr);
    return mspFrame[chan];
}

void rxMspFrameReceive(uint16_t *frame, int channelCount)
{
    for (int i = 0; i < channelCount; i++) {
        mspFrame[i] = frame[i];
    }

    // Any channels not provided will be reset to zero
    for (int i = channelCount; i < MAX_SUPPORTED_RC_CHANNEL_COUNT; i++) {
        mspFrame[i] = 0;
    }

    mspLastChannelCount = channelCount;
    rxMspFrameDone = true;
}

uint8_t rxMspGetLastChannelCount(void)
{
    return mspLastChannelCount;
}

static uint8_t rxMspFrameStatus(rxRuntimeConfig_t *rxRuntimeConfig)
{
    UNUSED(rxRuntimeConfig);

    if (!rxMspFrameDone) {
        return RX_FRAME_PENDING;
    }

    rxMspFrameDone = false;
    return RX_FRAME_COMPLETE;
}

void rxMspInit(const rxConfig_t *rxConfig, rxRuntimeConfig_t *rxRuntimeConfig)
{
    UNUSED(rxConfig);

    rxRuntimeConfig->channelCount = MAX_SUPPORTED_RC_CHANNEL_COUNT;
    rxRuntimeConfig->rxSignalTimeout = DELAY_5_HZ;
    rxRuntimeConfig->rcReadRawFn = rxMspReadRawRC;
    rxRuntimeConfig->rcFrameStatusFn = rxMspFrameStatus;
}

bool rxMspProcessRcInfo(sbuf_t *src)
{
    mspSetMspRcInfo_t pkt;
    if (!sbufReadDataSafe(src, &pkt, sizeof(pkt))) {
        return false;
    }

    if (pkt.sublinkID == 0) {
        rxLinkStatistics.uplinkTXPower = pkt.uplinkTXPower;
        rxLinkStatistics.downlinkTXPower = pkt.downlinkTXPower;

        memcpy(rxLinkStatistics.band, pkt.band, sizeof(rxLinkStatistics.band) - 1);
        rxLinkStatistics.band[sizeof(rxLinkStatistics.band) - 1] = '\0';
        sl_toupperptr(rxLinkStatistics.band);

        memcpy(rxLinkStatistics.mode, pkt.mode, sizeof(rxLinkStatistics.mode) - 1);
        rxLinkStatistics.mode[sizeof(rxLinkStatistics.mode) - 1] = '\0';
        sl_toupperptr(rxLinkStatistics.mode);
    }

    return true;
}
#endif
