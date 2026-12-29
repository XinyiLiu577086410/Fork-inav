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

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include <vector>

#include "gtest/gtest.h"

extern "C" {
#include "platform.h"

#include "common/crc.h"
#include "common/maths.h"
#include "common/streambuf.h"
#include "common/utils.h"
#include "drivers/serial.h"
#include "drivers/time.h"
#include "io/serial.h"
#include "rx/rx.h"
#include "rx/srxl2.h"
#include "rx/srxl2_types.h"
#include "rx/sumd.h"
#include "telemetry/telemetry.h"

// Accessors from rx_sumd_access.c
void testSumdReset(void);
void testSumdReceiveByte(uint8_t b);
uint8_t testSumdFrameStatus(rxRuntimeConfig_t *rxRuntimeConfig);
uint16_t testSumdReadRawRC(const rxRuntimeConfig_t *rxRuntimeConfig, uint8_t chan);
bool testSumdIsFrameDone(void);
void testSumdInjectFrameState(bool done, uint8_t channelCount);

// Accessors from rx_srxl2_access.c
void testSrxl2Reset(void);
uint8_t testSrxl2ProcessRaw(const uint8_t *data, unsigned len, rxRuntimeConfig_t *rxRuntimeConfig);
Srxl2State testSrxl2GetState(void);
}

namespace {

static timeUs_t fakeMicros = 0;
static uint16_t lastLqValue = 0;
static uint32_t lastBaudRate = 0;

static uint16_t computeSumdCrc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            if (crc & 0x8000) {
                crc = (uint16_t)((crc << 1) ^ 0x1021);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static std::vector<uint8_t> buildSumdFrame(uint8_t status, const std::vector<uint16_t> &rawChannels)
{
    std::vector<uint8_t> frame;
    frame.push_back(0xA8);
    frame.push_back(status);
    frame.push_back((uint8_t)rawChannels.size());
    for (uint16_t ch : rawChannels) {
        frame.push_back((uint8_t)(ch >> 8));
        frame.push_back((uint8_t)(ch & 0xFF));
    }
    const uint16_t crc = computeSumdCrc16(frame.data(), frame.size());
    frame.push_back((uint8_t)(crc >> 8));
    frame.push_back((uint8_t)(crc & 0xFF));
    return frame;
}

static void appendSrxl2Crc(std::vector<uint8_t> &pkt)
{
    const uint16_t crc = crc16_ccitt_update(0, pkt.data(), pkt.size());
    pkt.push_back((uint8_t)(crc >> 8));
    pkt.push_back((uint8_t)(crc & 0xFF));
}

} // namespace

extern "C" {

timeUs_t micros(void) { return fakeMicros; }
timeUs_t microsISR(void) { return fakeMicros; }

void lqTrackerSet(rxLinkQualityTracker_e *tracker, uint16_t lq)
{
    UNUSED(tracker);
    lastLqValue = lq;
}

void serialSetBaudRate(serialPort_t *instance, uint32_t baudRate)
{
    UNUSED(instance);
    lastBaudRate = baudRate;
}

uint32_t serialGetBaudRate(serialPort_t *instance)
{
    UNUSED(instance);
    return lastBaudRate;
}

bool serialIsIdle(serialPort_t *instance)
{
    UNUSED(instance);
    return false;
}

void serialWriteBuf(serialPort_t *instance, const uint8_t *data, int count)
{
    UNUSED(instance);
    UNUSED(data);
    UNUSED(count);
}

serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
{
    UNUSED(function);
    return nullptr;
}

serialPort_t *openSerialPort(serialPortIdentifier_e identifier, serialPortFunction_e function,
                             serialReceiveCallbackPtr rxCallback, void *rxCallbackData,
                             uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    UNUSED(identifier); UNUSED(function); UNUSED(rxCallback); UNUSED(rxCallbackData);
    UNUSED(baudRate); UNUSED(mode); UNUSED(options);
    return nullptr;
}

serialPort_t *telemetrySharedPort = nullptr;

bool telemetryCheckRxPortShared(const serialPortConfig_t *portConfig)
{
    UNUSED(portConfig);
    return false;
}

} // extern "C"

class RxSumdSrxl2BoundsTest : public ::testing::Test {
protected:
    rxRuntimeConfig_t runtimeCfg;
    uint16_t srxl2ChannelBuf[32];
    rxLinkQualityTracker_e dummyLqTracker;

    void SetUp() override
    {
        fakeMicros = 100000;
        lastLqValue = 0;
        lastBaudRate = 115200;
        memset(&runtimeCfg, 0, sizeof(runtimeCfg));
        memset(srxl2ChannelBuf, 0, sizeof(srxl2ChannelBuf));
        memset(&dummyLqTracker, 0, sizeof(dummyLqTracker));
        runtimeCfg.channelData = srxl2ChannelBuf;
        runtimeCfg.channelCount = 32;
        runtimeCfg.lqTracker = &dummyLqTracker;

        testSumdReset();
        testSrxl2Reset();
    }
};

TEST_F(RxSumdSrxl2BoundsTest, SumdValidFrameParsesMaxChannelsAndFailsafe)
{
    std::vector<uint16_t> channels(16);
    for (size_t i = 0; i < channels.size(); i++) {
        channels[i] = (uint16_t)((1000 + i * 50) * 8);
    }

    const auto frame = buildSumdFrame(0x01, channels);
    for (uint8_t b : frame) {
        testSumdReceiveByte(b);
    }
    EXPECT_TRUE(testSumdIsFrameDone());
    EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), RX_FRAME_COMPLETE);

    for (size_t i = 0; i < channels.size(); i++) {
        EXPECT_EQ(testSumdReadRawRC(&runtimeCfg, (uint8_t)i), (uint16_t)(1000 + i * 50));
    }

    // Failsafe frame
    fakeMicros += 10000;
    const auto fsFrame = buildSumdFrame(0x81, {12000, 12000, 8000, 12000});
    for (uint8_t b : fsFrame) {
        testSumdReceiveByte(b);
    }
    EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), (uint8_t)(RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE));
}

TEST_F(RxSumdSrxl2BoundsTest, SumdRejectsOversizedChannelCountInReceiveAndRecovers)
{
    for (uint8_t badCount : {17, 127, 255}) {
        fakeMicros += 10000; // trigger 4ms frame reset
        testSumdReceiveByte(0xA8);
        testSumdReceiveByte(0x01);
        testSumdReceiveByte(badCount);

        // Stream plenty of payload bytes to ensure no buffer overrun or uint8_t wrap
        for (int i = 0; i < 300; i++) {
            testSumdReceiveByte(0x55);
        }
        EXPECT_FALSE(testSumdIsFrameDone());
        EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), RX_FRAME_PENDING);
    }

    // Subsequent valid frame must still decode properly
    fakeMicros += 10000;
    const auto validFrame = buildSumdFrame(0x01, {12000, 12800, 9600, 14400});
    for (uint8_t b : validFrame) {
        testSumdReceiveByte(b);
    }
    EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), RX_FRAME_COMPLETE);
    EXPECT_EQ(testSumdReadRawRC(&runtimeCfg, 0), 1500);
    EXPECT_EQ(testSumdReadRawRC(&runtimeCfg, 1), 1600);
    EXPECT_EQ(testSumdReadRawRC(&runtimeCfg, 2), 1200);
    EXPECT_EQ(testSumdReadRawRC(&runtimeCfg, 3), 1800);
}

TEST_F(RxSumdSrxl2BoundsTest, SumdRejectsZeroChannelCount)
{
    const auto frame = buildSumdFrame(0x01, {});
    for (uint8_t b : frame) {
        testSumdReceiveByte(b);
    }
    EXPECT_FALSE(testSumdIsFrameDone());
    EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), RX_FRAME_PENDING);
}

TEST_F(RxSumdSrxl2BoundsTest, SumdFrameStatusRejectsOutOfRangeChannelCountBeforeCrcRead)
{
    for (uint8_t badCount : {0, 17, 127, 255}) {
        testSumdInjectFrameState(true, badCount);
        EXPECT_EQ(testSumdFrameStatus(&runtimeCfg), RX_FRAME_PENDING);
    }
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2RejectsShortAndOversizedPackets)
{
    for (unsigned len = 0; len <= 4; len++) {
        uint8_t buf[5] = {0xA6, (uint8_t)ControlData, (uint8_t)len, 0x00, 0x00};
        EXPECT_EQ(testSrxl2ProcessRaw(buf, len, &runtimeCfg), RX_FRAME_DROPPED);
    }

    uint8_t big[80] = {};
    big[0] = 0xA6;
    big[1] = (uint8_t)ControlData;
    big[2] = 81;
    EXPECT_EQ(testSrxl2ProcessRaw(big, 81, &runtimeCfg), RX_FRAME_DROPPED);
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2RejectsTruncatedHandshakeAndAcceptsValidBroadcast)
{
    // Handshake too short (length 5..13) with valid CRC
    for (uint8_t totalLen = 5; totalLen < sizeof(Srxl2HandshakeFrame); totalLen++) {
        std::vector<uint8_t> pkt(totalLen - 2, 0);
        pkt[0] = 0xA6;
        pkt[1] = (uint8_t)Handshake;
        pkt[2] = totalLen;
        appendSrxl2Crc(pkt);
        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_DROPPED);
    }

    // Valid broadcast handshake (14 bytes)
    Srxl2HandshakeFrame hs = {};
    hs.header.id = 0xA6;
    hs.header.packetType = Handshake;
    hs.header.length = sizeof(Srxl2HandshakeFrame);
    hs.payload.sourceDeviceId = 0x10;
    hs.payload.destinationDeviceId = Broadcast;
    hs.payload.baudSupported = 0;
    const uint16_t crc = crc16_ccitt_update(0, (const uint8_t *)&hs, sizeof(hs) - 2);
    hs.crcHigh = (uint8_t)(crc >> 8);
    hs.crcLow = (uint8_t)(crc & 0xFF);

    EXPECT_NE(testSrxl2ProcessRaw((const uint8_t *)&hs, sizeof(hs), &runtimeCfg), RX_FRAME_DROPPED);
    EXPECT_EQ(testSrxl2GetState(), Running);
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2RejectsTruncatedControlDataChannelDataAndVtx)
{
    // ControlData shorter than header + ControlDataSubHeader + CRC (7 bytes)
    for (uint8_t totalLen : {5, 6}) {
        std::vector<uint8_t> pkt(totalLen - 2, 0);
        pkt[0] = 0xA6;
        pkt[1] = (uint8_t)ControlData;
        pkt[2] = totalLen;
        appendSrxl2Crc(pkt);
        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_DROPPED);
    }

    // ChannelData shorter than header + ControlDataSubHeader + ChannelDataHeader + CRC (14 bytes)
    for (uint8_t totalLen : {7, 10, 13}) {
        std::vector<uint8_t> pkt(totalLen - 2, 0);
        pkt[0] = 0xA6;
        pkt[1] = (uint8_t)ControlData;
        pkt[2] = totalLen;
        pkt[3] = (uint8_t)ChannelData;
        pkt[4] = 0x00;
        appendSrxl2Crc(pkt);
        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_DROPPED);
    }

    // VTXData shorter than header + ControlDataSubHeader + VtxData + CRC (14 bytes)
    for (uint8_t totalLen : {7, 12, 13}) {
        std::vector<uint8_t> pkt(totalLen - 2, 0);
        pkt[0] = 0xA6;
        pkt[1] = (uint8_t)ControlData;
        pkt[2] = totalLen;
        pkt[3] = (uint8_t)VTXData;
        pkt[4] = 0x00;
        appendSrxl2Crc(pkt);
        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_DROPPED);
    }
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2RejectsChannelMaskExceedingReceivedPayload)
{
    // Header (3) + ControlDataSubHeader (2) + ChannelDataHeader (7) + 1 channel (2) + CRC (2) = 16 bytes
    // Claim all 32 channels in channelMask (would require 64 channel bytes!)
    std::vector<uint8_t> pkt;
    pkt.push_back(0xA6);
    pkt.push_back((uint8_t)ControlData);
    pkt.push_back(16);
    pkt.push_back((uint8_t)ChannelData);
    pkt.push_back(0x00);
    // Srxl2ChannelDataHeader: rssi (1), frameLosses (2), channelMask (4)
    pkt.push_back(80);
    pkt.push_back(0x00);
    pkt.push_back(0x00);
    pkt.push_back(0xFF);
    pkt.push_back(0xFF);
    pkt.push_back(0xFF);
    pkt.push_back(0xFF);
    // Only 2 bytes of channel data
    pkt.push_back(0x00);
    pkt.push_back(0x80);
    appendSrxl2Crc(pkt);

    srxl2ChannelBuf[0] = 0x1234;
    EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_DROPPED);
    EXPECT_EQ(srxl2ChannelBuf[0], 0x1234);
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2HandlesBit31AndFull32ChannelsWithoutSignedShiftUb)
{
    // Single channel at bit 31 (idx == 31 -> 1U << 31 must not trigger UBSan)
    {
        std::vector<uint8_t> pkt;
        pkt.push_back(0xA6);
        pkt.push_back((uint8_t)ControlData);
        pkt.push_back(16);
        pkt.push_back((uint8_t)ChannelData);
        pkt.push_back(0x00);
        pkt.push_back(90);   // rssi
        pkt.push_back(0x00); // frameLosses lo
        pkt.push_back(0x00); // frameLosses hi
        pkt.push_back(0x00); // channelMask bits 0..7
        pkt.push_back(0x00); // bits 8..15
        pkt.push_back(0x00); // bits 16..23
        pkt.push_back(0x80); // bit 31
        pkt.push_back(0x34); // ch31 lo
        pkt.push_back(0xAB); // ch31 hi
        appendSrxl2Crc(pkt);

        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_COMPLETE);
        EXPECT_EQ(srxl2ChannelBuf[31], 0xAB34);
    }

    // All 32 channels (12 header/sub + 64 payload + 2 CRC = 78 bytes <= 80)
    {
        std::vector<uint8_t> pkt;
        pkt.push_back(0xA6);
        pkt.push_back((uint8_t)ControlData);
        pkt.push_back(78);
        pkt.push_back((uint8_t)ChannelData);
        pkt.push_back(0x00);
        pkt.push_back(100);
        pkt.push_back(0x00);
        pkt.push_back(0x00);
        pkt.push_back(0xFF);
        pkt.push_back(0xFF);
        pkt.push_back(0xFF);
        pkt.push_back(0xFF);
        for (uint16_t i = 0; i < 32; i++) {
            uint16_t val = (uint16_t)(0x4000 + i * 0x0101);
            pkt.push_back((uint8_t)(val & 0xFF));
            pkt.push_back((uint8_t)(val >> 8));
        }
        appendSrxl2Crc(pkt);

        EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg), RX_FRAME_COMPLETE);
        for (uint16_t i = 0; i < 32; i++) {
            EXPECT_EQ(srxl2ChannelBuf[i], (uint16_t)(0x4000 + i * 0x0101));
        }
    }
}

TEST_F(RxSumdSrxl2BoundsTest, Srxl2HandlesZeroChannelMaskAsFailsafe)
{
    std::vector<uint8_t> pkt = {
        0xA6, (uint8_t)ControlData, 14,
        (uint8_t)ChannelData, 0x00,
        50, 0x00, 0x00,
        0x00, 0x00, 0x00, 0x00
    };
    appendSrxl2Crc(pkt);

    EXPECT_EQ(testSrxl2ProcessRaw(pkt.data(), (unsigned)pkt.size(), &runtimeCfg),
              (uint8_t)(RX_FRAME_COMPLETE | RX_FRAME_FAILSAFE));
}
