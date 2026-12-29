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

// Test-only access shim for osd_buffer_safety_unittest.cc.
// Includes the real io/osd.c translation unit so file-static helpers
// (osdDrawSingleElement, osdDisplayAdjustableDecimalValue, osdShowStats)
// and static state (osdDisplayPort, stats) can be exercised directly under ASan/UBSan.

#include "io/osd.c"

void testOsdSetDisplayPort(displayPort_t *dp)
{
    osdDisplayPort = dp;
}

void testOsdSetStats(int32_t flightStartMAh, int32_t flightStartMWh, uint8_t minSats, uint8_t maxSats)
{
    memset(&stats, 0, sizeof(stats));
    stats.flightStartMAh = flightStartMAh;
    stats.flightStartMWh = flightStartMWh;
    stats.min_sats = minSats;
    stats.max_sats = maxSats;
}

bool testOsdDrawSingleElement(uint8_t item)
{
    return osdDrawSingleElement(item);
}

void testOsdDisplayAdjustableDecimalValue(uint8_t elemPosX, uint8_t elemPosY, const char *str,
                                          uint8_t valueOffset, float value, uint8_t valueLength,
                                          uint8_t maxDecimals, adjustmentFunction_e adjFunc)
{
    osdDisplayAdjustableDecimalValue(elemPosX, elemPosY, str, valueOffset, value, valueLength, maxDecimals, adjFunc);
}

void testOsdShowStats(bool isSinglePageStatsCompatible, uint8_t page)
{
    osdShowStats(isSinglePageStatsCompatible, page);
}
