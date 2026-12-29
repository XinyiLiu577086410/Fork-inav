/*
 * This file is part of INAV.
 *
 * INAV is free software: you can redistribute it and/or modify this software
 * under the terms of the GNU General Public License as published by the Free
 * Software Foundation, either version 3 of the License, or (at your option) any
 * later version.
 *
 * INAV is distributed in the hope that it will be useful, but WITHOUT ANY
 * WARRANTY; without even the implied warranty of MERCHANTABILITY or FITNESS FOR
 * A PARTICULAR PURPOSE. See the GNU General Public License for more details.
 */

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "gtest/gtest.h"

extern "C" {
    #include "platform.h"
    #include "common/log.h"
    #include "terrain/terrain_io.h"
    #include "terrain/terrain_utils.h"
    #include "drivers/sdcard/sdcard.h"
    #include "blackbox/blackbox.h"
    #include "io/asyncfatfs/asyncfatfs.h"

    void testTerrainIoReset(void);
    const terrainIoState_t *testTerrainIoGetState(void);
}

namespace {

constexpr uint32_t kZeroReadThreshold = ((sizeof(gridBlock_t) + 511) / 512) * 2;
constexpr uint16_t kTestBlockCrc = 0x5A5A;

struct MockFile {
    int dummy;
};

struct MockEnv {
    bool sdInserted = true;
    bool sdFunctional = true;
    afatfsFilesystemState_e fsState = AFATFS_FILESYSTEM_STATE_READY;
    bool fsIdle = true;
    bool dirIsRoot = true;
    bool sdAccessGranted = true;
    bool sdAccessCurrentlyHeld = false;
    int sdAccessRequestCount = 0;
    int sdAccessReleaseCount = 0;
    bool fileEof = false;
    bool failCardOnNextRead = false;
    bool deferFcloseCallback = false;
    timeMs_t nowMs = 1000;

    gridBlock_t *pendingBlock = nullptr;
    enum GridCacheState lastSetStatus = GRID_CACHE_INVALID;
    int setStatusCalls = 0;

    MockFile fakeFile = { 1 };
    int fopenCalls = 0;
    int fseekCalls = 0;
    int fcloseCalls = 0;
    int freadCalls = 0;

    // Scripted sequence of return values for afatfs_fread().
    // Once exhausted, returns 0.
    uint32_t freadPlan[16] = {};
    int freadPlanLen = 0;
    int freadPlanIdx = 0;

    // Optional source image copied into destination buffer on non-zero reads.
    bool copySourceImage = false;
    gridBlock_t sourceImage = {};
    uint32_t sourceOffset = 0;
};

MockEnv gEnv;

} // namespace

extern "C" {

void _logf(logTopic_e topic, unsigned level, const char *fmt, ...)
{
    (void)topic;
    (void)level;
    (void)fmt;
}

timeMs_t millis(void)
{
    return gEnv.nowMs;
}

bool sdcard_isInserted(void)
{
    return gEnv.sdInserted;
}

bool sdcard_isFunctional(void)
{
    return gEnv.sdFunctional;
}

afatfsFilesystemState_e afatfs_getFilesystemState(void)
{
    return gEnv.fsState;
}

bool afatfs_isIdle(void)
{
    return gEnv.fsIdle;
}

bool afatfs_isCurrentDirRoot(void)
{
    return gEnv.dirIsRoot;
}

bool afatfs_chdir(afatfsFilePtr_t dirHandle)
{
    (void)dirHandle;
    gEnv.dirIsRoot = true;
    return true;
}

bool afatfs_fopen(const char *filename, const char *mode, afatfsFileCallback_t complete)
{
    (void)filename;
    (void)mode;
    gEnv.fopenCalls++;
    complete(reinterpret_cast<afatfsFilePtr_t>(&gEnv.fakeFile));
    return true;
}

afatfsOperationStatus_e afatfs_fseek(afatfsFilePtr_t file, int32_t offset, afatfsSeek_e whence)
{
    (void)file;
    (void)offset;
    (void)whence;
    gEnv.fseekCalls++;
    gEnv.sourceOffset = 0;
    return AFATFS_OPERATION_SUCCESS;
}

uint32_t afatfs_fread(afatfsFilePtr_t file, uint8_t *buffer, uint32_t len)
{
    (void)file;
    gEnv.freadCalls++;

    if (gEnv.failCardOnNextRead) {
        gEnv.failCardOnNextRead = false;
        gEnv.sdFunctional = false;
        return 0;
    }

    uint32_t toRead = 0;
    if (gEnv.freadPlanIdx < gEnv.freadPlanLen) {
        toRead = gEnv.freadPlan[gEnv.freadPlanIdx++];
    }
    if (toRead > len) {
        toRead = len;
    }
    if (toRead > 0) {
        if (gEnv.copySourceImage) {
            memcpy(buffer, reinterpret_cast<const uint8_t *>(&gEnv.sourceImage) + gEnv.sourceOffset, toRead);
            gEnv.sourceOffset += toRead;
        } else {
            memset(buffer, 0xA5, toRead);
        }
    }
    return toRead;
}

bool afatfs_feof(afatfsFilePtr_t file)
{
    (void)file;
    return gEnv.fileEof;
}

bool afatfs_fclose(afatfsFilePtr_t file, afatfsCallback_t callback)
{
    (void)file;
    gEnv.fcloseCalls++;
    if (!gEnv.deferFcloseCallback) {
        callback();
    }
    return true;
}

bool requestToSdCardAccess(void)
{
    gEnv.sdAccessRequestCount++;
    if (gEnv.sdAccessGranted) {
        gEnv.sdAccessCurrentlyHeld = true;
        return true;
    }
    return false;
}

void releaseSdCardAccess(void)
{
    gEnv.sdAccessReleaseCount++;
    gEnv.sdAccessCurrentlyHeld = false;
}

gridBlock_t *getGridBlockToRead(void)
{
    return gEnv.pendingBlock;
}

void setGridStatus(gridBlock_t *gridBlock, enum GridCacheState state)
{
    (void)gridBlock;
    gEnv.lastSetStatus = state;
    gEnv.setStatusCalls++;
    if (state == GRID_CACHE_INVALID || state == GRID_CACHE_VALID) {
        gEnv.pendingBlock = nullptr;
    }
}

uint32_t eastBlocks(gridBlock_t *gridBlock)
{
    (void)gridBlock;
    return 100;
}

uint16_t getBlockCrc(gridBlock_t *grid)
{
    (void)grid;
    return kTestBlockCrc;
}

} // extern "C"

namespace {

class TerrainIoWatchdogTest : public ::testing::Test {
protected:
    gridBlock_t block = {};

    void SetUp() override
    {
        gEnv = MockEnv{};
        testTerrainIoReset();

        memset(&block, 0, sizeof(block));
        block.latDegrees = 49;
        block.lonDegrees = 16;
        block.grid_idx_x = 12;
        block.grid_idx_y = 34;
        gEnv.pendingBlock = &block;
    }

    void advanceToReadState()
    {
        // IDLE -> CHANGE_DIR -> OPEN_FILE -> (callback: SEEK) -> READ
        loadGridToCacheTask(0);
        ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CHANGE_DIR);
        loadGridToCacheTask(0);
        ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_OPEN_FILE);
        loadGridToCacheTask(0);
        ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_SEEK);
        loadGridToCacheTask(0);
        ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_READ);
    }
};

TEST_F(TerrainIoWatchdogTest, ZeroReadWatchdogTripsAfterPartialSectorRead)
{
    // Sector 1 succeeds (512 bytes), then all subsequent reads return 0 bytes (non-EOF).
    gEnv.freadPlan[0] = 512;
    gEnv.freadPlanLen = 1;

    advanceToReadState();

    // Sector 1 read succeeds and yields SD card access back to blackbox.
    loadGridToCacheTask(0);
    EXPECT_EQ(testTerrainIoGetState()->bytesRead, 512u);
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, 0u);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_READ);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);

    // Subsequent zero-byte reads must increment readsZeroBytesCount even though bytesRead > 0.
    for (uint32_t i = 1; i <= kZeroReadThreshold; i++) {
        loadGridToCacheTask(0);
        EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, i);
        EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_READ);
    }

    // One more zero-byte read exceeds the watchdog threshold and transitions to TERRAIN_IO_CLOSE.
    loadGridToCacheTask(0);
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, kZeroReadThreshold + 1);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE);
    EXPECT_EQ(gEnv.lastSetStatus, GRID_CACHE_INVALID);

    const int releasesBeforeClose = gEnv.sdAccessReleaseCount;

    // Next task call closes the file and resets the state machine, releasing SD access.
    loadGridToCacheTask(0);
    EXPECT_EQ(gEnv.fcloseCalls, 1);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_IDLE);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
    EXPECT_GT(gEnv.sdAccessReleaseCount, releasesBeforeClose);
    EXPECT_FALSE(isTerrainIoFailure());
}

TEST_F(TerrainIoWatchdogTest, SdCardFailureAfterPartialSectorReadTriggersHardFailure)
{
    // Sector 1 succeeds (512 bytes), then SD card fails during the next read.
    gEnv.freadPlan[0] = 512;
    gEnv.freadPlanLen = 1;

    advanceToReadState();

    loadGridToCacheTask(0);
    EXPECT_EQ(testTerrainIoGetState()->bytesRead, 512u);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_READ);

    const int releasesBeforeFailure = gEnv.sdAccessReleaseCount;
    gEnv.failCardOnNextRead = true;

    loadGridToCacheTask(0);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_FAILURE);
    EXPECT_TRUE(isTerrainIoFailure());
    EXPECT_EQ(gEnv.lastSetStatus, GRID_CACHE_INVALID);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
    EXPECT_GT(gEnv.sdAccessReleaseCount, releasesBeforeFailure);
}

TEST_F(TerrainIoWatchdogTest, TransientZeroReadsAfterPartialSectorReadStillSucceed)
{
    // Prepare a valid gridBlock_t image to be streamed across 3 sectors with 2 transient 0-byte reads.
    memset(&gEnv.sourceImage, 0, sizeof(gEnv.sourceImage));
    gEnv.sourceImage.grid_idx_x = block.grid_idx_x;
    gEnv.sourceImage.grid_idx_y = block.grid_idx_y;
    gEnv.sourceImage.latDegrees = block.latDegrees;
    gEnv.sourceImage.lonDegrees = block.lonDegrees;
    gEnv.sourceImage.crc = kTestBlockCrc;
    gEnv.sourceImage.version = TERRAIN_TER_FILE_FORMAT_VERSION;
    gEnv.sourceImage.spacing = TERRAIN_SPACING;
    gEnv.copySourceImage = true;

    gEnv.freadPlan[0] = 512;
    gEnv.freadPlan[1] = 0;
    gEnv.freadPlan[2] = 0;
    gEnv.freadPlan[3] = 512;
    gEnv.freadPlan[4] = sizeof(gridBlock_t) - 1024;
    gEnv.freadPlanLen = 5;

    advanceToReadState();

    loadGridToCacheTask(0); // 512
    EXPECT_EQ(testTerrainIoGetState()->bytesRead, 512u);
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, 0u);

    loadGridToCacheTask(0); // 0
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, 1u);
    loadGridToCacheTask(0); // 0
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, 2u);

    loadGridToCacheTask(0); // 512
    EXPECT_EQ(testTerrainIoGetState()->bytesRead, 1024u);

    loadGridToCacheTask(0); // remaining bytes -> finishGridBlockRead
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_IDLE);
    EXPECT_EQ(gEnv.lastSetStatus, GRID_CACHE_VALID);
    EXPECT_EQ(testTerrainIoGetState()->readsZeroBytesCount, 0u);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
    EXPECT_NE(testTerrainIoGetState()->datFile, nullptr);
}

TEST_F(TerrainIoWatchdogTest, HardFailureOnSdRemovalDuringReadInvalidatesGridBlock)
{
    advanceToReadState();
    ASSERT_EQ(gEnv.lastSetStatus, GRID_CACHE_READING);
    ASSERT_NE(testTerrainIoGetState()->gridBlock, nullptr);

    // Simulate SD card removal while a block is actively in GRID_CACHE_READING
    gEnv.sdInserted = false;
    const int releasesBefore = gEnv.sdAccessReleaseCount;

    loadGridToCacheTask(1000);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_FAILURE);
    EXPECT_TRUE(isTerrainIoFailure());
    EXPECT_EQ(testTerrainIoGetState()->gridBlock, nullptr);
    EXPECT_EQ(gEnv.lastSetStatus, GRID_CACHE_INVALID);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
    EXPECT_GT(gEnv.sdAccessReleaseCount, releasesBefore);
}

TEST_F(TerrainIoWatchdogTest, HardFailureOnUnexpectedCallbackInvalidatesGridBlock)
{
    advanceToReadState();
    ASSERT_EQ(gEnv.lastSetStatus, GRID_CACHE_READING);
    ASSERT_NE(testTerrainIoGetState()->gridBlock, nullptr);

    // Unexpected open callback while in TERRAIN_IO_READ triggers hardFailure()
    terrainIoOpenedFileCallback(nullptr);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_FAILURE);
    EXPECT_TRUE(isTerrainIoFailure());
    EXPECT_EQ(testTerrainIoGetState()->gridBlock, nullptr);
    EXPECT_EQ(gEnv.lastSetStatus, GRID_CACHE_INVALID);
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
}

TEST_F(TerrainIoWatchdogTest, ClosePendingTimeoutTriggersHardFailureAndReleasesSdAccess)
{
    // Drive into TERRAIN_IO_CLOSE via zero-read watchdog while SD access is held
    gEnv.freadPlanLen = 0;
    advanceToReadState();

    for (uint32_t i = 0; i <= kZeroReadThreshold; i++) {
        loadGridToCacheTask(1000);
    }
    ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE);
    ASSERT_TRUE(testTerrainIoGetState()->sdAccessHeld);
    ASSERT_TRUE(gEnv.sdAccessCurrentlyHeld);

    // Stall afatfs_fclose() callback indefinitely
    gEnv.deferFcloseCallback = true;
    const timeUs_t closeStartUs = 2000000;
    loadGridToCacheTask(closeStartUs);
    EXPECT_EQ(gEnv.fcloseCalls, 1);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE_PENDING);
    EXPECT_TRUE(testTerrainIoGetState()->sdAccessHeld);

    // At exact timeout boundary, still waiting
    loadGridToCacheTask(closeStartUs + TERRAIN_IO_CLOSE_TIMEOUT_US);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE_PENDING);
    EXPECT_FALSE(isTerrainIoFailure());

    // Past timeout boundary -> hardFailure() releases SD lock
    const int releasesBeforeTimeout = gEnv.sdAccessReleaseCount;
    loadGridToCacheTask(closeStartUs + TERRAIN_IO_CLOSE_TIMEOUT_US + 1);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_FAILURE);
    EXPECT_TRUE(isTerrainIoFailure());
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
    EXPECT_GT(gEnv.sdAccessReleaseCount, releasesBeforeTimeout);

    // Late close callback after hardFailure() is ignored safely
    terrainIoClosedFileCallback();
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_FAILURE);
}

TEST_F(TerrainIoWatchdogTest, ClosePendingCompletingBeforeTimeoutResetsCleanly)
{
    gEnv.freadPlanLen = 0;
    advanceToReadState();

    for (uint32_t i = 0; i <= kZeroReadThreshold; i++) {
        loadGridToCacheTask(1000);
    }
    ASSERT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE);

    gEnv.deferFcloseCallback = true;
    const timeUs_t closeStartUs = 5000000;
    loadGridToCacheTask(closeStartUs);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE_PENDING);

    loadGridToCacheTask(closeStartUs + TERRAIN_IO_CLOSE_TIMEOUT_US / 2);
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_CLOSE_PENDING);

    terrainIoClosedFileCallback();
    EXPECT_EQ(testTerrainIoGetState()->status, TERRAIN_IO_IDLE);
    EXPECT_FALSE(isTerrainIoFailure());
    EXPECT_FALSE(testTerrainIoGetState()->sdAccessHeld);
    EXPECT_FALSE(gEnv.sdAccessCurrentlyHeld);
}

} // namespace
