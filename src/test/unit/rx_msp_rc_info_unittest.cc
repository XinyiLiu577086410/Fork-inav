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

extern "C" {
#include <stdint.h>
#include <string.h>

#include "common/streambuf.h"
#include "rx/msp.h"
#include "rx/rx.h"

rxLinkStatistics_t rxLinkStatistics;
}

#include "gtest/gtest.h"

class RxMspRcInfoTest : public ::testing::Test {
protected:
    uint8_t buf[32];
    sbuf_t sbuf;

    void SetUp() override {
        memset(&rxLinkStatistics, 0x55, sizeof(rxLinkStatistics));
        memset(buf, 0, sizeof(buf));
        sbufInit(&sbuf, buf, buf + sizeof(buf));
    }

    sbuf_t *reader() {
        sbufSwitchToReader(&sbuf, buf);
        return &sbuf;
    }

    void writePayload(uint8_t sublinkId, uint16_t uplinkTxPower, uint16_t downlinkTxPower,
                      const char band[4], const char mode[6]) {
        sbufWriteU8(&sbuf, sublinkId);
        sbufWriteU16(&sbuf, uplinkTxPower);
        sbufWriteU16(&sbuf, downlinkTxPower);
        sbufWriteData(&sbuf, band, 4);
        sbufWriteData(&sbuf, mode, 6);
    }
};

TEST_F(RxMspRcInfoTest, UnterminatedBandAndModeAreNulTerminatedAndUppercased)
{
    const char rawBand[4] = {'a', 'b', 'c', 'd'};
    const char rawMode[6] = {'l', 'o', 'r', 'a', '1', '2'};

    writePayload(0, 250, 100, rawBand, rawMode);

    ASSERT_TRUE(rxMspProcessRcInfo(reader()));
    EXPECT_EQ(rxLinkStatistics.uplinkTXPower, 250);
    EXPECT_EQ(rxLinkStatistics.downlinkTXPower, 100);

    EXPECT_EQ(rxLinkStatistics.band[sizeof(rxLinkStatistics.band) - 1], '\0');
    EXPECT_LE(strlen(rxLinkStatistics.band), sizeof(rxLinkStatistics.band) - 1);
    EXPECT_STREQ(rxLinkStatistics.band, "ABC");

    EXPECT_EQ(rxLinkStatistics.mode[sizeof(rxLinkStatistics.mode) - 1], '\0');
    EXPECT_LE(strlen(rxLinkStatistics.mode), sizeof(rxLinkStatistics.mode) - 1);
    EXPECT_STREQ(rxLinkStatistics.mode, "LORA1");
}

TEST_F(RxMspRcInfoTest, ShortNulTerminatedStringsPreserveTerminationAndUppercase)
{
    const char rawBand[4] = {'9', '0', '\0', 'x'};
    const char rawMode[6] = {'f', 's', 'k', '\0', 'y', 'z'};

    writePayload(0, 500, 25, rawBand, rawMode);

    ASSERT_TRUE(rxMspProcessRcInfo(reader()));
    EXPECT_EQ(rxLinkStatistics.uplinkTXPower, 500);
    EXPECT_EQ(rxLinkStatistics.downlinkTXPower, 25);
    EXPECT_STREQ(rxLinkStatistics.band, "90");
    EXPECT_STREQ(rxLinkStatistics.mode, "FSK");
    EXPECT_EQ(rxLinkStatistics.band[sizeof(rxLinkStatistics.band) - 1], '\0');
    EXPECT_EQ(rxLinkStatistics.mode[sizeof(rxLinkStatistics.mode) - 1], '\0');
}

TEST_F(RxMspRcInfoTest, NonZeroSublinkIdIsIgnored)
{
    memset(&rxLinkStatistics, 0, sizeof(rxLinkStatistics));
    rxLinkStatistics.uplinkTXPower = 123;
    memcpy(rxLinkStatistics.band, "2G", 3);
    memcpy(rxLinkStatistics.mode, "FLRC", 5);

    const char rawBand[4] = {'a', 'b', 'c', 'd'};
    const char rawMode[6] = {'e', 'f', 'g', 'h', 'i', 'j'};
    writePayload(1, 999, 888, rawBand, rawMode);

    ASSERT_TRUE(rxMspProcessRcInfo(reader()));
    EXPECT_EQ(rxLinkStatistics.uplinkTXPower, 123);
    EXPECT_STREQ(rxLinkStatistics.band, "2G");
    EXPECT_STREQ(rxLinkStatistics.mode, "FLRC");
}

TEST_F(RxMspRcInfoTest, TruncatedPayloadIsRejected)
{
    uint8_t shortPayload[14] = {0};
    sbufWriteData(&sbuf, shortPayload, sizeof(shortPayload));

    EXPECT_FALSE(rxMspProcessRcInfo(reader()));
}
