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

#include "gtest/gtest.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <string>
#include <vector>

extern "C" {

#include "platform.h"

#include "drivers/display.h"
#include "drivers/osd_symbols.h"

#include "io/osd.h"
#include "io/osd/custom_elements.h"

#include "programming/global_variables.h"
#include "programming/logic_condition.h"

extern osdCustomElement_t osdCustomElements_SystemArray[MAX_CUSTOM_ELEMENTS];
extern uint8_t prevLength[MAX_CUSTOM_ELEMENTS];

osdConfig_t osdConfig_System;

/* ---- Controllable stubs ---- */
static int32_t fakeGvValues[MAX_GLOBAL_VARIABLES];
static int32_t fakeLcValues[MAX_LOGIC_CONDITIONS];

int32_t gvGet(uint8_t index)
{
    return (index < MAX_GLOBAL_VARIABLES) ? fakeGvValues[index] : 0;
}

int logicConditionGetValue(int8_t conditionId)
{
    return (conditionId >= 0 && conditionId < MAX_LOGIC_CONDITIONS) ? fakeLcValues[conditionId] : 0;
}

bool isDJICompatibleVideoSystem(const osdConfig_t *config)
{
    UNUSED(config);
    return false;
}

struct TwoByteCharCall {
    uint8_t x;
    uint8_t y;
    uint16_t c;
};

static int displayWriteCallCount = 0;
static uint8_t lastWriteX = 0;
static uint8_t lastWriteY = 0;
static std::string lastWriteStr;
static std::vector<TwoByteCharCall> twoByteCharCalls;

int displayWrite(displayPort_t *instance, uint8_t x, uint8_t y, const char *s)
{
    UNUSED(instance);
    displayWriteCallCount++;
    lastWriteX = x;
    lastWriteY = y;
    lastWriteStr = s;
    return 0;
}

int displayWriteChar(displayPort_t *instance, uint8_t x, uint8_t y, uint16_t c)
{
    UNUSED(instance);
    twoByteCharCalls.push_back({ x, y, c });
    return 0;
}

} /* extern "C" */

namespace {

template <size_t N>
struct GuardedBuffer {
    static constexpr uint8_t kGuardByte = 0xA5;
    static constexpr uint8_t kPoisonByte = 0x5A;

    uint8_t guardBefore[16];
    char buff[N];
    uint8_t guardAfter[16];

    void init()
    {
        memset(guardBefore, kGuardByte, sizeof(guardBefore));
        memset(buff, kPoisonByte, sizeof(buff));
        memset(guardAfter, kGuardByte, sizeof(guardAfter));
    }

    void expectGuardsIntact() const
    {
        for (size_t i = 0; i < sizeof(guardBefore); i++) {
            EXPECT_EQ(guardBefore[i], kGuardByte) << "guardBefore corrupted at " << i;
        }
        for (size_t i = 0; i < sizeof(guardAfter); i++) {
            EXPECT_EQ(guardAfter[i], kGuardByte) << "guardAfter corrupted at " << i;
        }
    }
};

} /* namespace */

class OsdCustomElementsTest : public ::testing::Test {
protected:
    displayPort_t fakeDisplayPort;

    void SetUp() override
    {
        memset(&fakeDisplayPort, 0, sizeof(fakeDisplayPort));
        memset(&osdConfig_System, 0, sizeof(osdConfig_System));
        memset(osdCustomElements_SystemArray, 0, sizeof(osdCustomElements_SystemArray));
        memset(prevLength, 0, sizeof(prevLength));
        memset(fakeGvValues, 0, sizeof(fakeGvValues));
        memset(fakeLcValues, 0, sizeof(fakeLcValues));

        displayWriteCallCount = 0;
        lastWriteX = 0;
        lastWriteY = 0;
        lastWriteStr.clear();
        twoByteCharCalls.clear();
    }
};

TEST_F(OsdCustomElementsTest, ThreeMaxLengthTextPartsDoNotOverflow32ByteBuffer)
{
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[0];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_TEXT;
    /* 15 chars + NUL -> 3 * 15 = 45 chars if unguarded against 32-byte buff */
    memcpy(elem->osdCustomElementText, "0123456789abcde", 16);

    GuardedBuffer<32> frame;
    frame.init();

    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 0, 5, 6);

    frame.expectGuardsIntact();
    EXPECT_EQ(frame.buff[31], '\0');
    EXPECT_EQ(displayWriteCallCount, 1);
    EXPECT_EQ(lastWriteX, 5);
    EXPECT_EQ(lastWriteY, 6);
    EXPECT_EQ(lastWriteStr, "0123456789ABCDE0123456789ABCDE0");
    EXPECT_EQ(lastWriteStr.size(), 31U);
    EXPECT_EQ(customElementLength(0), 31U);
}

TEST_F(OsdCustomElementsTest, Unterminated16ByteTextPartDoesNotOverflow)
{
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[0];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_TEXT;
    /* No NUL byte anywhere inside the 16-byte text array */
    memcpy(elem->osdCustomElementText, "abcdefghijklmnop", OSD_CUSTOM_ELEMENT_TEXT_SIZE);

    GuardedBuffer<32> frame;
    frame.init();

    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 0, 1, 2);

    frame.expectGuardsIntact();
    EXPECT_EQ(frame.buff[31], '\0');
    EXPECT_EQ(lastWriteStr, "ABCDEFGHIJKLMNOPABCDEFGHIJKLMNO");
    EXPECT_EQ(lastWriteStr.size(), 31U);
}

TEST_F(OsdCustomElementsTest, NumericAndIconPartsNearBufferEndDoNotOverflow)
{
    /* 15 + 15 = 30 chars, leaving only 1 char before NUL for a 6-char GV_5 */
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[0];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_GV_5;
    elem->part[2].value = 0;
    memcpy(elem->osdCustomElementText, "0123456789abcde", 16);
    fakeGvValues[0] = 12345;

    GuardedBuffer<32> frame;
    frame.init();

    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 0, 0, 0);

    frame.expectGuardsIntact();
    EXPECT_EQ(frame.buff[31], '\0');
    EXPECT_EQ(lastWriteStr.size(), 31U);
    EXPECT_EQ(lastWriteStr.substr(0, 30), "0123456789ABCDE0123456789ABCDE");

    /* When 0 chars remain, a 2-byte icon must not write OOB or invoke displayWriteChar */
    twoByteCharCalls.clear();
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_ICON_STATIC;
    elem->part[2].value = 0x123;

    GuardedBuffer<31> tightFrame;
    tightFrame.init();

    customElementDrawElement(&fakeDisplayPort, tightFrame.buff, sizeof(tightFrame.buff), 0, 0, 0);

    tightFrame.expectGuardsIntact();
    EXPECT_EQ(tightFrame.buff[30], '\0');
    EXPECT_EQ(lastWriteStr, "0123456789ABCDE0123456789ABCDE");
    EXPECT_TRUE(twoByteCharCalls.empty());
}

TEST_F(OsdCustomElementsTest, ClearPrevLengthBlankPaddingStaysWithinBounds)
{
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[0];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_GV;
    elem->visibility.value = 0;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_TEXT;
    memcpy(elem->osdCustomElementText, "0123456789abcde", 16);

    GuardedBuffer<32> frame;
    frame.init();
    fakeGvValues[0] = 1;
    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 0, 2, 3);
    EXPECT_EQ(prevLength[0], 31U);

    /* Hide element -> pads 31 SYM_BLANK chars cleanly within 32-byte buffer */
    frame.init();
    fakeGvValues[0] = 0;
    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 0, 2, 3);

    frame.expectGuardsIntact();
    EXPECT_EQ(frame.buff[31], '\0');
    EXPECT_EQ(lastWriteStr, std::string(31, SYM_BLANK));
    EXPECT_EQ(prevLength[0], 0U);

    /* Even if prevLength exceeds buffSize - 1, blank padding must clamp to buffSize - 1 */
    prevLength[0] = 50;
    GuardedBuffer<16> smallFrame;
    smallFrame.init();

    customElementDrawElement(&fakeDisplayPort, smallFrame.buff, sizeof(smallFrame.buff), 0, 2, 3);

    smallFrame.expectGuardsIntact();
    EXPECT_EQ(smallFrame.buff[15], '\0');
    EXPECT_EQ(lastWriteStr, std::string(15, SYM_BLANK));
    EXPECT_EQ(prevLength[0], 0U);
}

TEST_F(OsdCustomElementsTest, NormalShortCustomElementRendersAndClearsTrailingChars)
{
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[1];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_GV_3;
    elem->part[1].value = 1;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_ICON_STATIC;
    elem->part[2].value = 0x123;
    memcpy(elem->osdCustomElementText, "bat:", 5);
    fakeGvValues[1] = 42;

    GuardedBuffer<32> frame;
    frame.init();

    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 1, 10, 4);

    frame.expectGuardsIntact();
    EXPECT_EQ(lastWriteStr, std::string("BAT:  42") + static_cast<char>(SYM_BLANK));
    EXPECT_EQ(customElementLength(1), 9U);
    ASSERT_EQ(twoByteCharCalls.size(), 1U);
    EXPECT_EQ(twoByteCharCalls[0].x, 18U);
    EXPECT_EQ(twoByteCharCalls[0].y, 4U);
    EXPECT_EQ(twoByteCharCalls[0].c, 0x123U);

    /* Shorten element to just "BAT:" and verify trailing 5 chars are cleared with SYM_BLANK */
    elem->part[1].type = CUSTOM_ELEMENT_TYPE_NONE;
    elem->part[2].type = CUSTOM_ELEMENT_TYPE_NONE;
    twoByteCharCalls.clear();
    frame.init();

    customElementDrawElement(&fakeDisplayPort, frame.buff, sizeof(frame.buff), 1, 10, 4);

    frame.expectGuardsIntact();
    EXPECT_EQ(lastWriteStr, std::string("BAT:") + std::string(5, SYM_BLANK));
    EXPECT_EQ(customElementLength(1), 4U);
    EXPECT_TRUE(twoByteCharCalls.empty());
}

TEST_F(OsdCustomElementsTest, EdgeCaseBufferSizesAndInvalidIndexAreSafe)
{
    osdCustomElement_t *elem = &osdCustomElements_SystemArray[0];
    elem->visibility.type = CUSTOM_ELEMENT_VISIBILITY_ALWAYS;
    elem->part[0].type = CUSTOM_ELEMENT_TYPE_TEXT;
    memcpy(elem->osdCustomElementText, "hello", 6);

    GuardedBuffer<1> oneByteFrame;
    oneByteFrame.init();
    customElementDrawElement(&fakeDisplayPort, oneByteFrame.buff, sizeof(oneByteFrame.buff), 0, 0, 0);
    oneByteFrame.expectGuardsIntact();
    EXPECT_EQ(oneByteFrame.buff[0], '\0');
    EXPECT_EQ(lastWriteStr, "");

    displayWriteCallCount = 0;
    customElementDrawElement(&fakeDisplayPort, oneByteFrame.buff, 0, 0, 0, 0);
    customElementDrawElement(&fakeDisplayPort, NULL, 32, 0, 0, 0);
    customElementDrawElement(&fakeDisplayPort, oneByteFrame.buff, 1, MAX_CUSTOM_ELEMENTS, 0, 0);
    EXPECT_EQ(displayWriteCallCount, 0);
    EXPECT_EQ(customElementLength(MAX_CUSTOM_ELEMENTS), 1U);
}
