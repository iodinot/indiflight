/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <cstring>
#include "gtest/gtest.h"

extern "C" {
#include "platform.h"
#include "common/utils.h"
#undef STATIC_ASSERT
#define STATIC_ASSERT(condition, name) static_assert((condition), #name)
#include "pg/bus_spi.h"
#include "drivers/sdcard.h"
#include "drivers/sdcard_impl.h"
#include "drivers/sdcard_standard.h"
#include "drivers/sdmmc_sdio.h"
#include "pg/sdio.h"

sdcard_t sdcard;
sdioConfig_t sdioConfig_System;
SD_CardInfo_t SD_CardInfo;
SD_CardType_t SD_CardType;
}

namespace {
uint32_t nowMs;
SD_Error_t readResult;
SD_Error_t writeResult;
bool cardReady;
unsigned initCalls;
#ifdef STM32H7
unsigned abortWriteCalls;
#endif
unsigned completionCalls;
uint8_t *completedBuffer;
sdcardBlockOperation_e completedOperation;
alignas(32) uint8_t block[512];

void completed(sdcardBlockOperation_e operation, uint32_t blockIndex, uint8_t *buffer, uint32_t callbackData)
{
    EXPECT_EQ(2048u, blockIndex);
    EXPECT_EQ(17u, callbackData);
    completionCalls++;
    completedBuffer = buffer;
    completedOperation = operation;
}

class SdioTest : public testing::Test {
protected:
    void SetUp() override
    {
        std::memset(&sdcard, 0, sizeof(sdcard));
        SD_CardInfo.CardCapacity = 7864320;
        sdcard.enabled = true;
        sdcard.state = SDCARD_STATE_READY;
        SD_CardType = SD_HIGH_CAPACITY;
        nowMs = 0;
        readResult = SD_OK;
        writeResult = SD_OK;
        cardReady = true;
        initCalls = completionCalls = 0;
#ifdef STM32H7
        abortWriteCalls = 0;
#endif
        completedBuffer = nullptr;
    }
};

TEST_F(SdioTest, ReadFailureReportsNullBufferAndReturnsFromPoll)
{
    ASSERT_TRUE(sdcardSdioVTable.sdcard_readBlock(2048, block, completed, 17));
    readResult = SD_ERROR;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(nullptr, completedBuffer);
    EXPECT_EQ(SDCARD_BLOCK_OPERATION_READ, completedOperation);
    EXPECT_EQ(1u, initCalls);
    EXPECT_EQ(1u, sdcard.failureCount);
}

TEST_F(SdioTest, RepeatedReadFailuresDisableCardAfterBoundedRetries)
{
    readResult = SD_ERROR;
    for (unsigned i = 0; i < SDCARD_MAX_CONSECUTIVE_FAILURES; i++) {
        ASSERT_TRUE(sdcardSdioVTable.sdcard_readBlock(2048, block, completed, 17));
        sdcardSdioVTable.sdcard_poll();
    }
    EXPECT_EQ(SDCARD_MAX_CONSECUTIVE_FAILURES, completionCalls);
    EXPECT_EQ(SDCARD_STATE_NOT_PRESENT, sdcard.state);
    EXPECT_FALSE(sdcardSdioVTable.sdcard_isFunctional());
}

TEST_F(SdioTest, ReadTimeoutReportsFailureAndReturnsFromPoll)
{
    ASSERT_TRUE(sdcardSdioVTable.sdcard_readBlock(2048, block, completed, 17));
    readResult = SD_BUSY;
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(0u, completionCalls);
    nowMs = 1000;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(nullptr, completedBuffer);
}

TEST_F(SdioTest, SuccessfulReadReturnsOriginalBuffer)
{
    ASSERT_TRUE(sdcardSdioVTable.sdcard_readBlock(2048, block, completed, 17));
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(block, completedBuffer);
    EXPECT_EQ(0u, sdcard.failureCount);
}

TEST_F(SdioTest, WriteFailureReportsNullBufferAndReturnsFromPoll)
{
    ASSERT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));
    writeResult = SD_ERROR;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(nullptr, completedBuffer);
    EXPECT_EQ(SDCARD_BLOCK_OPERATION_WRITE, completedOperation);
    EXPECT_EQ(1u, sdcard.failureCount);
}

TEST_F(SdioTest, WriteTimeoutStartsWhenTransferIsSubmitted)
{
    nowMs = 1000;
    writeResult = SD_BUSY;
    ASSERT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));

    nowMs += SDCARD_TIMEOUT_WRITE_MSEC;
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(0u, completionCalls);

    nowMs++;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
#ifdef STM32H7
    EXPECT_EQ(1u, abortWriteCalls);
#endif
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(nullptr, completedBuffer);
    EXPECT_EQ(1u, sdcard.failureCount);
}

TEST_F(SdioTest, SuccessfulWriteWaitsUntilCardLeavesProgrammingState)
{
    cardReady = false;
    ASSERT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));

    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    nowMs = 10;
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(0u, completionCalls);

    cardReady = true;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(block, completedBuffer);
    EXPECT_EQ(SDCARD_BLOCK_OPERATION_WRITE, completedOperation);
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
}

TEST_F(SdioTest, ProgrammingTimeoutReportsFailureAcrossClockWrapAndAllowsRetry)
{
    nowMs = UINT32_MAX - 10;
    cardReady = false;
    ASSERT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    nowMs++;
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(0u, completionCalls);

    nowMs += SDCARD_TIMEOUT_WRITE_MSEC;
    EXPECT_FALSE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(nullptr, completedBuffer);
    EXPECT_EQ(1u, sdcard.failureCount);

    cardReady = true;
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    ASSERT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));
    sdcardSdioVTable.sdcard_poll();
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(2u, completionCalls);
    EXPECT_EQ(block, completedBuffer);
    EXPECT_EQ(0u, sdcard.failureCount);
}

#ifdef STM32H7
TEST_F(SdioTest, H7StartsARealWriteEvenWhenLegacyCacheIsConfigured)
{
    sdcardConfig_t config = {};
    config.mode = SDCARD_MODE_SDIO;
    sdioConfig_System.useCache = 1;
    sdcardSdioVTable.sdcard_init(&config, nullptr);
    sdioConfig_System.useCache = 0;
    ASSERT_TRUE(sdcardSdioVTable.sdcard_poll());
    ASSERT_EQ(SDCARD_OPERATION_SUCCESS, sdcardSdioVTable.sdcard_beginWriteBlocks(2048, 4));

    EXPECT_EQ(SDCARD_OPERATION_IN_PROGRESS, sdcardSdioVTable.sdcard_writeBlock(2048, block, completed, 17));
    EXPECT_EQ(0u, completionCalls);
    EXPECT_TRUE(sdcardSdioVTable.sdcard_poll());
    EXPECT_EQ(1u, completionCalls);
    EXPECT_EQ(block, completedBuffer);
}
#endif
}

extern "C" {
uint32_t millis(void) { return nowMs; }
bool sdcard_isInserted(void) { return true; }
bool SD_Initialize_LL(DMA_Stream_TypeDef *) { return true; }
SD_Error_t SD_Init(void) { initCalls++; return SD_OK; }
bool SD_GetState(void) { return cardReady; }
SD_Error_t SD_GetCardInfo(void) { return SD_OK; }
SD_Error_t SD_CheckRead(void) { return readResult; }
SD_Error_t SD_CheckWrite(void) { return writeResult; }
#ifdef STM32H7
void SD_AbortWrite(void)
{
    EXPECT_EQ(0u, completionCalls);
    abortWriteCalls++;
}
#endif
SD_Error_t SD_ReadBlocks_DMA(uint64_t, uint32_t *, uint32_t, uint32_t) { return SD_OK; }
SD_Error_t SD_WriteBlocks_DMA(uint64_t, uint32_t *, uint32_t, uint32_t) { return SD_OK; }
}
