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
// Includes the real io/osd_dji_hd.c translation unit so file-static
// djiFormatMessages() can be exercised directly under ASan/UBSan.

#include "io/osd_dji_hd.c"

bool testDjiFormatMessages(char *buff, size_t buffSize)
{
    return djiFormatMessages(buff, buffSize);
}
