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


#include <stddef.h>
#include <string.h>

#include "config/config_reset.h"
#include "config/parameter_group.h"
#include "config/parameter_group_ids.h"

#include "common/string_light.h"
#include "common/maths.h"

#include "programming/logic_condition.h"
#include "programming/global_variables.h"

#include "io/osd.h"
#include "io/osd/custom_elements.h"

#include "drivers/osd_symbols.h"

PG_REGISTER_ARRAY_WITH_RESET_FN(osdCustomElement_t, MAX_CUSTOM_ELEMENTS, osdCustomElements, PG_OSD_CUSTOM_ELEMENTS_CONFIG, 1);

STATIC_UNIT_TESTED uint8_t prevLength[MAX_CUSTOM_ELEMENTS];

void pgResetFn_osdCustomElements(osdCustomElement_t *instance)
{
    for (int i = 0; i < MAX_CUSTOM_ELEMENTS; i++) {
        RESET_CONFIG(osdCustomElement_t, &instance[i],
            .part[0]              = {.type = CUSTOM_ELEMENT_TYPE_NONE, .value = 0},
            .part[1]              = {.type = CUSTOM_ELEMENT_TYPE_NONE, .value = 0},
            .part[2]              = {.type = CUSTOM_ELEMENT_TYPE_NONE, .value = 0},
            .visibility           = {.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS, .value = 0},
            .osdCustomElementText   = { 0, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
        );
    }
}

bool isCustomelementVisible(const osdCustomElement_t* customElement){
    if(customElement->visibility.type == CUSTOM_ELEMENT_VISIBILITY_ALWAYS){
        return true;
    }

    if(customElement->visibility.type == CUSTOM_ELEMENT_VISIBILITY_GV && gvGet(customElement->visibility.value)){
        return true;
    }

    if(customElement->visibility.type == CUSTOM_ELEMENT_VISIBILITY_LOGIC_CON && logicConditionGetValue(customElement->visibility.value)){
        return true;
    }

    return false;
}

static uint8_t customElementWriteIcon(osdCustomElementScreenBuffer_t *buf, uint8_t partIndex, uint16_t iconValue)
{
    if (buf->totalSeek >= buf->maxLength) {
        return 0;
    }

    if (iconValue > UINT8_MAX) {
        *buf->buff = SYM_BLANK;
        buf->twoByteChar[partIndex].index = buf->totalSeek;
        buf->twoByteChar[partIndex].icon = iconValue;
    } else {
        *buf->buff = (uint8_t)iconValue;
    }

    return 1;
}

static uint8_t customElementWriteCentiNumber(osdCustomElementScreenBuffer_t *buf, int32_t centivalue, int maxDecimals, uint8_t length)
{
    const uint8_t remaining = buf->maxLength - buf->totalSeek;
    if (remaining == 0 || length == 0) {
        return 0;
    }

    char numBuf[16] = {0};
    const uint8_t formattedLen = MIN(length, (uint8_t)(sizeof(numBuf) - 1));
    osdFormatCentiNumber(numBuf, centivalue, 1, maxDecimals, 0, formattedLen, false);

    uint8_t writtenLen = 0;
    while (writtenLen < formattedLen && numBuf[writtenLen] != '\0') {
        writtenLen++;
    }

    const uint8_t toCopy = MIN(writtenLen, remaining);
    memcpy(buf->buff, numBuf, toCopy);
    return toCopy;
}

void customElementDrawPart(osdCustomElementScreenBuffer_t *osdCustomElementScreenBuffer, uint8_t customElementIndex, uint8_t customElementItemIndex){
    const osdCustomElement_t* customElement = osdCustomElements(customElementIndex);
    const int customPartType = osdCustomElements(customElementIndex)->part[customElementItemIndex].type;
    const int customPartValue = osdCustomElements(customElementIndex)->part[customElementItemIndex].value;
    uint8_t currentSeek = 0;

    switch (customPartType) {
        case CUSTOM_ELEMENT_TYPE_GV_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -9, 9) * (int32_t)100), 0, 2);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -99, 99) * (int32_t)100), 0, 3);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_3:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -999, 999) * (int32_t)100), 0, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_4:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -9999, 9999) * (int32_t)100), 0, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_5:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -99999, 99999) * (int32_t)100), 0, 6);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_1_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -99, 99) * (int32_t)10), 1, 3);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_1_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -999, 999)), 2, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_2_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -999, 999) * (int32_t)10), 1, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_2_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)constrain(gvGet(customPartValue), -9999, 9999), 2, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_3_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -9999, 9999) * (int32_t)10), 1, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_3_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)constrain(gvGet(customPartValue), -99999, 99999), 2, 6);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_GV_FLOAT_4_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(gvGet(customPartValue), -99999, 99999) * (int32_t)10), 1, 6);
            break;
        }

        case CUSTOM_ELEMENT_TYPE_LC_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -9, 9) * (int32_t)100), 0, 2);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -99, 99) * (int32_t)100), 0, 3);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_3:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -999, 999) * (int32_t)100), 0, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_4:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -9999, 9999) * (int32_t)100), 0, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_5:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -99999, 99999) * (int32_t)100), 0, 6);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_1_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -99, 99) * (int32_t)10), 1, 3);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_1_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -999, 999)), 2, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_2_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -999, 999) * (int32_t)10), 1, 4);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_2_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)constrain(logicConditionGetValue(customPartValue), -9999, 9999), 2, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_3_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -9999, 9999) * (int32_t)10), 1, 5);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_3_2:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)constrain(logicConditionGetValue(customPartValue), -99999, 99999), 2, 6);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_LC_FLOAT_4_1:
        {
            currentSeek = customElementWriteCentiNumber(osdCustomElementScreenBuffer, (int32_t)(constrain(logicConditionGetValue(customPartValue), -99999, 99999) * (int32_t)10), 1, 6);
            break;
        }

        case CUSTOM_ELEMENT_TYPE_ICON_GV:
        {
            currentSeek = customElementWriteIcon(osdCustomElementScreenBuffer, customElementItemIndex, (uint16_t)gvGet(customPartValue));
            break;
        }
        case CUSTOM_ELEMENT_TYPE_ICON_LC:
        {
            currentSeek = customElementWriteIcon(osdCustomElementScreenBuffer, customElementItemIndex, (uint16_t)logicConditionGetValue(customPartValue));
            break;
        }
        case CUSTOM_ELEMENT_TYPE_ICON_STATIC:
        {
            currentSeek = customElementWriteIcon(osdCustomElementScreenBuffer, customElementItemIndex, (uint16_t)customPartValue);
            break;
        }
        case CUSTOM_ELEMENT_TYPE_TEXT:
        {
            const uint8_t remaining = osdCustomElementScreenBuffer->maxLength - osdCustomElementScreenBuffer->totalSeek;
            const uint8_t maxChars = MIN((uint8_t)OSD_CUSTOM_ELEMENT_TEXT_SIZE, remaining);
            uint8_t i;
            for (i = 0; i < maxChars; i++) {
                if (customElement->osdCustomElementText[i] == 0) {
                    break;
                }
                osdCustomElementScreenBuffer->buff[i] = sl_toupper((unsigned char)customElement->osdCustomElementText[i]);
            }
            currentSeek = i;
            break;
        }
    }

    osdCustomElementScreenBuffer->totalSeek += currentSeek;
    osdCustomElementScreenBuffer->buff += currentSeek;
}

void customElementDrawElement(displayPort_t *osdDisplayPort, char *buff, size_t buffSize, uint8_t customElementIndex, uint8_t x, uint8_t y)
{
    if (buff == NULL || buffSize == 0 || customElementIndex >= MAX_CUSTOM_ELEMENTS) {
        return;
    }

    const size_t maxLen = buffSize - 1;
    osdCustomElementScreenBuffer_t osdCustomElementScreenBuffer = {
        .buffStart = buff,
        .buff = buff,
        .maxLength = (uint8_t)MIN(maxLen, (size_t)UINT8_MAX),
        .totalSeek = 0
    };

    ////////////////////////////////////////////////////////////////////////////////////////
    // prepare buffer
    const osdCustomElement_t *customElement = osdCustomElements(customElementIndex);
    if (isCustomelementVisible(customElement)) {
        for (uint8_t i = 0; i < CUSTOM_ELEMENTS_PARTS; ++i) {
            customElementDrawPart(&osdCustomElementScreenBuffer, customElementIndex, i);
        }
    }
    ////////////////////////////////////////////////////////////////////////////////////////

    ////////////////////////////////////////////////////////////////////////////////////////
    // add blank symbol to clear prev osd element symbols
    const uint8_t targetLength = MIN(prevLength[customElementIndex], osdCustomElementScreenBuffer.maxLength);
    for (uint8_t i = osdCustomElementScreenBuffer.totalSeek; i < targetLength; i++) {
        *osdCustomElementScreenBuffer.buff++ = SYM_BLANK;
    }
    *osdCustomElementScreenBuffer.buff = '\0';
    prevLength[customElementIndex] = osdCustomElementScreenBuffer.totalSeek;
    /////////////////////////////////////////////////////////////////////////////////////


    /////////////////////////////////////////////////////////////////////////////////////
    // draw simple buffer
    displayWrite(osdDisplayPort, x, y, osdCustomElementScreenBuffer.buffStart);
    //////////////////////////////////////////////////////////////////////////////////

    /////////////////////////////////////////////////////////////////////////////////////
    // draw 16 bit icons
    for (int i = 0; i < CUSTOM_ELEMENTS_PARTS; ++i) {
        twoByteChar_t *twoByteChar = &(osdCustomElementScreenBuffer.twoByteChar[i]);
        if (twoByteChar->icon > UINT8_MAX) {
            displayWriteChar(osdDisplayPort, x + twoByteChar->index, y, twoByteChar->icon);
        }
    }
    //////////////////////////////////////////////////////////////////////////////////
}

uint8_t customElementLength(uint8_t customElementIndex)
{
    if (customElementIndex >= MAX_CUSTOM_ELEMENTS) {
        return 1;
    }
    return prevLength[customElementIndex] ? prevLength[customElementIndex] : 1;
}
