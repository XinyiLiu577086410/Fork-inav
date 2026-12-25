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

// Test-only access shim for fc_msp_setting_info_unittest.cc:
// Include fc/settings.h to pull in the generated SETTING_MAX_NAME_LENGTH, then
// override SETTING_MAX_WORD_LENGTH to a smaller single-word length (12) so the
// test reproduces any target where the longest multi-word setting name is split
// across words (SETTING_MAX_WORD_LENGTH + 1 < SETTING_MAX_NAME_LENGTH).
// Before the fix, mspSettingInfoCommand() allocated name_buf[SETTING_MAX_WORD_LENGTH+1]
// and immediately triggered an ASan stack-buffer-overflow on max-length names.

#include "platform.h"
#include "fc/settings.h"

#ifndef FC_VERSION_MAJOR
#define FC_VERSION_MAJOR 10
#endif
#ifndef FC_VERSION_MINOR
#define FC_VERSION_MINOR 0
#endif
#ifndef FC_VERSION_PATCH_LEVEL
#define FC_VERSION_PATCH_LEVEL 0
#endif

#undef SETTING_MAX_WORD_LENGTH
#define SETTING_MAX_WORD_LENGTH 12

#include "fc/fc_msp.c"
