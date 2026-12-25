/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of FITNESS FOR A PARTICULAR
 * PURPOSE. See the GNU General Public License for more details.
 */

// Regression tests for serial RX ISR .bss buffer overflows in:
// 1. src/main/rx/ibus.c: leading 0x00 before sync matched ibusSyncByte == 0
//    with ibusFrameSize == 0, overflowing ibus[32] by up to 224 bytes.
// 2. src/main/rx/ghst.c: unchecked frame.len allowed ghstFrameIdx to write past
//    sizeof(ghstIncomingFrame) (18 bytes) into adjacent .bss globals.
// 3. src/main/rx/jetiexbus.c: EXBUS_START_REQUEST_FRAME set max size to
//    EXBUS_MAX_CHANNEL_FRAME_SIZE (40/56) instead of EXBUS_MAX_REQUEST_FRAME_SIZE
//    (32) and lacked a lower bound on msgLen (< EXBUS_OVERHEAD = 8), allowing
//    overflow of jetiExBusRequestFrame[32].

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"

    #include "common/crc.h"
    #include "common/maths.h"
    #include "common/time.h"

    #include "drivers/serial.h"
    #include "drivers/time.h"

    #include "io/serial.h"

    #include "rx/rx.h"
    #include "rx/ibus.h"
    #include "rx/ghst.h"
    #include "rx/ghst_protocol.h"
    #include "rx/jetiexbus.h"

    uint16_t ibusCalculateChecksum(const uint8_t *ibusPacket, size_t packetLength);

    extern volatile bool ghstFrameAvailable;
    extern ghstFrame_t ghstIncomingFrame;
    extern ghstFrame_t ghstValidatedFrame;
    uint8_t ghstFrameCRC(ghstFrame_t *pGhstFrame);
    void ghstDataReceive(uint16_t c, void *data);
}

static timeUs_t fakeTimeUs = 0;
static serialPort_t fakeSerialPort = {};
static serialPortConfig_t fakeSerialPortConfig = {};
static serialReceiveCallbackPtr capturedRxCallback = NULL;
static void *capturedRxCallbackData = NULL;

extern "C" {
    timeUs_t micros(void) { return fakeTimeUs; }
    timeUs_t microsISR(void) { return fakeTimeUs; }
    timeMs_t millis(void) { return fakeTimeUs / 1000; }

    serialPortConfig_t *findSerialPortConfig(serialPortFunction_e function)
    {
        (void)function;
        return &fakeSerialPortConfig;
    }

    serialPort_t *openSerialPort(serialPortIdentifier_e identifier,
                                 serialPortFunction_e function,
                                 serialReceiveCallbackPtr rxCallback,
                                 void *rxCallbackData,
                                 uint32_t baudrate,
                                 portMode_t mode,
                                 portOptions_t options)
    {
        (void)identifier;
        (void)function;
        (void)baudrate;
        (void)mode;
        (void)options;
        capturedRxCallback = rxCallback;
        capturedRxCallbackData = rxCallbackData;
        return &fakeSerialPort;
    }

    bool serialIsIdle(serialPort_t *instance)
    {
        (void)instance;
        return true;
    }

    void serialWriteBuf(serialPort_t *instance, const uint8_t *data, int count)
    {
        (void)instance;
        (void)data;
        (void)count;
    }

    void lqTrackerSet(rxLinkQualityTracker_e *lqTracker, uint16_t rawValue)
    {
        (void)lqTracker;
        (void)rawValue;
    }

    bool isSerialPortShared(const serialPortConfig_t *portConfig, uint32_t functionMask, serialPortFunction_e sharedWithFunction)
    {
        (void)portConfig;
        (void)functionMask;
        (void)sharedWithFunction;
        return false;
    }

    void initSharedIbusTelemetry(serialPort_t *port)
    {
        (void)port;
    }

    uint8_t respondToIbusRequest(uint8_t *ibusPacket)
    {
        (void)ibusPacket;
        return 0;
    }
}

namespace {

class RxSerialIsrBoundsTest : public ::testing::Test {
protected:
    void SetUp() override
    {
        fakeTimeUs = 10000;
        memset(&fakeSerialPort, 0, sizeof(fakeSerialPort));
        memset(&fakeSerialPortConfig, 0, sizeof(fakeSerialPortConfig));
        fakeSerialPortConfig.identifier = SERIAL_PORT_USART1;
        capturedRxCallback = NULL;
        capturedRxCallbackData = NULL;
    }

    void feedBytes(serialReceiveCallbackPtr cb, const uint8_t *data, size_t len, timeUs_t stepUs = 10)
    {
        for (size_t i = 0; i < len; i++) {
            fakeTimeUs += stepUs;
            cb(data[i], capturedRxCallbackData);
        }
    }
};

TEST_F(RxSerialIsrBoundsTest, IbusLeadingZerosBurstDoesNotOverflowAndRecovers)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(ibusInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    // Advance past IBUS_FRAME_GAP (500 us) so frame position starts at 0.
    fakeTimeUs += 2000;

    // 64 leading 0x00 bytes before sync used to match ibusSyncByte == 0 with
    // ibusFrameSize == 0 and overflow ibus[32] into .bss.
    uint8_t zeros[64];
    memset(zeros, 0, sizeof(zeros));
    feedBytes(capturedRxCallback, zeros, sizeof(zeros), 10);

    EXPECT_EQ(RX_FRAME_PENDING, rxRuntime.rcFrameStatusFn(&rxRuntime));

    // Immediately follow (no 500 us gap) with a valid 32-byte IA6B packet.
    // Because all leading 0x00 bytes were rejected, ibusFramePosition is still 0
    // and the valid packet must be accepted immediately.
    uint8_t packet[32];
    memset(packet, 0, sizeof(packet));
    packet[0] = 0x20;
    packet[1] = 0x40;
    for (int ch = 0; ch < 14; ch++) {
        const uint16_t val = static_cast<uint16_t>(1500 + ch);
        packet[2 + ch * 2] = val & 0xFF;
        packet[2 + ch * 2 + 1] = (val >> 8) & 0xFF;
    }
    const uint16_t chksum = ibusCalculateChecksum(packet, sizeof(packet));
    packet[30] = chksum & 0xFF;
    packet[31] = (chksum >> 8) & 0xFF;

    feedBytes(capturedRxCallback, packet, sizeof(packet), 10);

    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntime.rcFrameStatusFn(&rxRuntime));
    EXPECT_EQ(1500u, rxRuntime.rcReadRawFn(&rxRuntime, 0));
    EXPECT_EQ(1501u, rxRuntime.rcReadRawFn(&rxRuntime, 1));
    EXPECT_EQ(1513u, rxRuntime.rcReadRawFn(&rxRuntime, 13));
}

TEST_F(RxSerialIsrBoundsTest, IbusValidIa6FrameAndExtraTrailingBytesSafe)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(ibusInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    fakeTimeUs += 2000;

    // Valid 31-byte IA6 packet: sync 0x55, 14 channels (28 bytes), 2-byte additive checksum.
    uint8_t ia6Packet[31];
    memset(ia6Packet, 0, sizeof(ia6Packet));
    ia6Packet[0] = 0x55;
    uint16_t sum = 0;
    for (int ch = 0; ch < 14; ch++) {
        const uint16_t val = static_cast<uint16_t>(1200 + ch * 10);
        ia6Packet[1 + ch * 2] = val & 0xFF;
        ia6Packet[1 + ch * 2 + 1] = (val >> 8) & 0xFF;
        sum = static_cast<uint16_t>(sum + val);
    }
    ia6Packet[29] = sum & 0xFF;
    ia6Packet[30] = (sum >> 8) & 0xFF;

    feedBytes(capturedRxCallback, ia6Packet, sizeof(ia6Packet), 10);
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntime.rcFrameStatusFn(&rxRuntime));
    EXPECT_EQ(1200u, rxRuntime.rcReadRawFn(&rxRuntime, 0));
    EXPECT_EQ(1210u, rxRuntime.rcReadRawFn(&rxRuntime, 1));

    // Feed 64 garbage bytes with no frame gap: must never overflow ibus[32].
    uint8_t extra[64];
    memset(extra, 0xAA, sizeof(extra));
    feedBytes(capturedRxCallback, extra, sizeof(extra), 10);
}

TEST_F(RxSerialIsrBoundsTest, GhstOversizedAndUndersizedLengthsDoNotOverflow)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(ghstRxInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    // Fill ghstValidatedFrame (adjacent to ghstIncomingFrame in .bss) with canary bytes.
    uint8_t canary[sizeof(ghstValidatedFrame)];
    memset(canary, 0xA5, sizeof(canary));
    memcpy(&ghstValidatedFrame, canary, sizeof(ghstValidatedFrame));
    ghstFrameAvailable = false;

    // Test oversized (250, 17 -> fullFrameLength 252, 19 > 18) and undersized (0, 1 -> < 4) lengths.
    const uint8_t badLengths[] = { 250, 17, 0, 1 };
    for (uint8_t badLen : badLengths) {
        fakeTimeUs += 2000;
        uint8_t burst[64];
        memset(burst, 0x5A, sizeof(burst));
        burst[0] = GHST_ADDR_FC;
        burst[1] = badLen;
        feedBytes(capturedRxCallback, burst, sizeof(burst), 5);

        EXPECT_FALSE(ghstFrameAvailable) << "badLen=" << static_cast<int>(badLen);
        EXPECT_EQ(0, memcmp(&ghstValidatedFrame, canary, sizeof(ghstValidatedFrame)))
            << "Canary corrupted for badLen=" << static_cast<int>(badLen);
        EXPECT_EQ(RX_FRAME_PENDING, rxRuntime.rcFrameStatusFn(&rxRuntime));
    }
}

TEST_F(RxSerialIsrBoundsTest, GhstValidRcFrameDecodesAfterMalformedBurst)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(ghstRxInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    // First hit it with an oversized len=250 burst.
    fakeTimeUs += 2000;
    uint8_t burst[64];
    memset(burst, 0xEE, sizeof(burst));
    burst[0] = GHST_ADDR_FC;
    burst[1] = 250;
    feedBytes(capturedRxCallback, burst, sizeof(burst), 5);
    EXPECT_FALSE(ghstFrameAvailable);

    // Now send a valid 14-byte GHST RC channels frame.
    fakeTimeUs += 2000;
    ghstFrame_t validFrame = {};
    validFrame.frame.addr = GHST_ADDR_FC;
    validFrame.frame.len = GHST_UL_RC_CHANS_SIZE; // 12 (type + 10 payload + crc)
    validFrame.frame.type = GHST_UL_RC_CHANS_HS4_5TO8;

    ghstPayloadPulses_t pulses = {};
    pulses.ch1to4.ch1 = GHST_RC_CTR_VAL_12BIT;
    pulses.ch1to4.ch2 = GHST_RC_CTR_VAL_12BIT;
    pulses.ch1to4.ch3 = GHST_RC_CTR_VAL_12BIT;
    pulses.ch1to4.ch4 = GHST_RC_CTR_VAL_12BIT;
    pulses.cha = GHST_RC_CTR_VAL_8BIT;
    pulses.chb = GHST_RC_CTR_VAL_8BIT;
    pulses.chc = GHST_RC_CTR_VAL_8BIT;
    pulses.chd = GHST_RC_CTR_VAL_8BIT;
    memcpy(validFrame.frame.payload, &pulses, sizeof(pulses));
    validFrame.bytes[GHST_FRAME_SIZE - 1] = ghstFrameCRC(&validFrame);

    feedBytes(capturedRxCallback, validFrame.bytes, GHST_FRAME_SIZE, 5);

    const uint8_t status = rxRuntime.rcFrameStatusFn(&rxRuntime);
    EXPECT_NE(0u, status & RX_FRAME_COMPLETE);
    EXPECT_NE(0u, status & RX_FRAME_PROCESSING_REQUIRED);
    EXPECT_TRUE(rxRuntime.rcProcessFrameFn(&rxRuntime));
    EXPECT_EQ(1500u, rxRuntime.rcReadRawFn(&rxRuntime, 0));
    EXPECT_EQ(1500u, rxRuntime.rcReadRawFn(&rxRuntime, 4));
}

TEST_F(RxSerialIsrBoundsTest, JetiExBusMalformedRequestAndChannelFramesDoNotOverflow)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(jetiExBusInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    // Request frames (0x3D): buffer is EXBUS_MAX_REQUEST_FRAME_SIZE (32).
    // Test msgLen below EXBUS_OVERHEAD (0..7) and above 32 (33, 40, 255) with 60-byte burst.
    const uint8_t badReqLens[] = { 0, 1, 2, 3, 4, 5, 6, 7, 33, 40, 255 };
    for (uint8_t msgLen : badReqLens) {
        fakeTimeUs += 2000;
        uint8_t burst[60];
        memset(burst, 0xCC, sizeof(burst));
        burst[0] = 0x3D; // EXBUS_START_REQUEST_FRAME
        burst[1] = 0x01;
        burst[2] = msgLen;
        burst[3] = 0x01;
        burst[4] = 0x3A;
        burst[5] = 0x00;

        feedBytes(capturedRxCallback, burst, sizeof(burst), 10);
        EXPECT_EQ(EXBUS_STATE_ZERO, jetiExBusRequestState) << "req msgLen=" << static_cast<int>(msgLen);
        EXPECT_EQ(RX_FRAME_PENDING, rxRuntime.rcFrameStatusFn(&rxRuntime));
    }

    // Channel frames (0x3E): buffer is EXBUS_MAX_CHANNEL_FRAME_SIZE (40).
    // Test msgLen below EXBUS_OVERHEAD (0..7) and above 40 (41, 255) with 60-byte burst.
    const uint8_t badChanLens[] = { 0, 1, 6, 7, 41, 255 };
    for (uint8_t msgLen : badChanLens) {
        fakeTimeUs += 2000;
        uint8_t burst[60];
        memset(burst, 0xDD, sizeof(burst));
        burst[0] = 0x3E; // EXBUS_START_CHANNEL_FRAME
        burst[1] = 0x03;
        burst[2] = msgLen;
        burst[3] = 0x01;
        burst[4] = 0x31;
        burst[5] = 0x20;

        feedBytes(capturedRxCallback, burst, sizeof(burst), 10);
        EXPECT_EQ(RX_FRAME_PENDING, rxRuntime.rcFrameStatusFn(&rxRuntime)) << "chan msgLen=" << static_cast<int>(msgLen);
    }
}

TEST_F(RxSerialIsrBoundsTest, JetiExBusValidRequestAndChannelFramesDecodeCleanly)
{
    rxConfig_t rxCfg = {};
    rxRuntimeConfig_t rxRuntime = {};
    ASSERT_TRUE(jetiExBusInit(&rxCfg, &rxRuntime));
    ASSERT_NE(nullptr, capturedRxCallback);

    // Valid 8-byte EX telemetry request frame (minimum valid length == EXBUS_OVERHEAD).
    fakeTimeUs += 2000;
    uint8_t reqFrame[8] = { 0x3D, 0x01, 0x08, 0x01, 0x3A, 0x00, 0x00, 0x00 };
    const uint16_t reqCrc = jetiExBusCalcCRC16(reqFrame, 6);
    reqFrame[6] = reqCrc & 0xFF;
    reqFrame[7] = (reqCrc >> 8) & 0xFF;

    feedBytes(capturedRxCallback, reqFrame, sizeof(reqFrame), 10);
    EXPECT_EQ(EXBUS_STATE_RECEIVED, jetiExBusRequestState);
    EXPECT_TRUE(jetiExBusCanTx);

    // Valid 40-byte 16-channel EX Bus channel frame.
    fakeTimeUs += 2000;
    uint8_t chanFrame[40];
    memset(chanFrame, 0, sizeof(chanFrame));
    chanFrame[0] = 0x3E; // EXBUS_START_CHANNEL_FRAME
    chanFrame[1] = 0x03; // EXBUS_CHANNELDATA
    chanFrame[2] = sizeof(chanFrame);
    chanFrame[3] = 0x01;
    chanFrame[4] = 0x31;
    chanFrame[5] = 32; // 16 channels * 2 bytes
    for (int ch = 0; ch < 16; ch++) {
        const uint16_t encoded = static_cast<uint16_t>((1500 + ch) << 3);
        chanFrame[6 + ch * 2] = encoded & 0xFF;
        chanFrame[6 + ch * 2 + 1] = (encoded >> 8) & 0xFF;
    }
    const uint16_t chanCrc = jetiExBusCalcCRC16(chanFrame, sizeof(chanFrame) - 2);
    chanFrame[38] = chanCrc & 0xFF;
    chanFrame[39] = (chanCrc >> 8) & 0xFF;

    feedBytes(capturedRxCallback, chanFrame, sizeof(chanFrame), 10);
    EXPECT_EQ(RX_FRAME_COMPLETE, rxRuntime.rcFrameStatusFn(&rxRuntime));
    EXPECT_EQ(1500u, rxRuntime.rcReadRawFn(&rxRuntime, 0));
    EXPECT_EQ(1515u, rxRuntime.rcReadRawFn(&rxRuntime, 15));
}

} // namespace
