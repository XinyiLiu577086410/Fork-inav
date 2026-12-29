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
// Includes the real rx/sumd.c translation unit so static ISR/parser state
// can be tested directly under ASan/UBSan.

#include <string.h>

typedef struct USART_TypeDef_s USART_TypeDef;

#include "rx/sumd.c"

void testSumdReset(void)
{
    sumdFrameDone = false;
    sumdChannelCount = 0;
    crc = 0;
    memset(sumd, 0, sizeof(sumd));
    memset(sumdChannels, 0, sizeof(sumdChannels));
}

void testSumdReceiveByte(uint8_t b)
{
    sumdDataReceive(b, NULL);
}

uint8_t testSumdFrameStatus(rxRuntimeConfig_t *rxRuntimeConfig)
{
    return sumdFrameStatus(rxRuntimeConfig);
}

uint16_t testSumdReadRawRC(const rxRuntimeConfig_t *rxRuntimeConfig, uint8_t chan)
{
    return sumdReadRawRC(rxRuntimeConfig, chan);
}

bool testSumdIsFrameDone(void)
{
    return sumdFrameDone;
}

void testSumdInjectFrameState(bool done, uint8_t channelCount)
{
    sumdFrameDone = done;
    sumdChannelCount = channelCount;
}
