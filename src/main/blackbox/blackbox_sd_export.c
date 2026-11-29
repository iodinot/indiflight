/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "platform.h"

#if defined(USE_MSP_BLACKBOX_SD_EXPORT) && defined(USE_BLACKBOX) && defined(USE_SDCARD)

#include <string.h>

#include "blackbox/blackbox.h"
#include "blackbox/blackbox_sd_export.h"
#include "drivers/sdcard.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "io/asyncfatfs/asyncfatfs.h"

#define BB_EXPORT_VERSION 1
#define BB_EXPORT_CHUNK 256
#define BB_EXPORT_IDLE_US (3000000U)
#define BB_EXPORT_SCAN_LIMIT_US (30000000U)
#define BB_EXPORT_ENTRIES_PER_POLL 8

typedef enum { BB_START, BB_INFO, BB_READ, BB_CLOSE } bbOp_e;
typedef enum {
    BB_OK, BB_PENDING, BB_DENIED, BB_UNAVAILABLE, BB_NO_LOG, BB_SESSION,
    BB_OFFSET, BB_IO_ERROR, BB_IN_USE
} bbStatus_e;
typedef enum { IDLE, OPEN_ROOT, SCAN, READY, READ_CHUNK, RESULT, CLOSING } bbState_e;

static struct {
    bbState_e state;
    bbStatus_e result;
    uint32_t token;
    timeUs_t lastRequest, started;
    bool inLogs, bestInLogs, found;
    uint32_t bestNumber;
    fatDirectoryEntry_t logs, best;
    afatfsFilePtr_t file;
    afatfsFinder_t finder;
    uint32_t offset;
    uint16_t count, target;
    uint8_t chunk[BB_EXPORT_CHUNK];
} transfer;

static bool filesystemReady(void)
{
    return blackboxConfig()->device == BLACKBOX_DEVICE_SDCARD && sdcard_isInserted() && sdcard_isFunctional()
        && afatfs_getFilesystemState() == AFATFS_FILESYSTEM_STATE_READY;
}

static bool exportAllowed(void)
{
    return !ARMING_FLAG(ARMED) && blackboxMayEditConfig();
}

static void closeTransfer(void)
{
    if (transfer.file && !afatfs_fclose(transfer.file, NULL)) {
        transfer.state = CLOSING;
    } else {
        transfer.file = NULL;
        transfer.state = IDLE;
    }
}

static void result(bbStatus_e status)
{
    transfer.result = status;
    transfer.state = RESULT;
}

static bool logfileNumber(const fatDirectoryEntry_t *entry, uint32_t *number)
{
    if ((entry->attrib & (FAT_FILE_ATTRIBUTE_DIRECTORY | FAT_FILE_ATTRIBUTE_VOLUME_ID)) || !entry->fileSize
        || memcmp(entry->filename, "LOG", 3) || memcmp(entry->filename + 8, "BFL", 3)) {
        return false;
    }
    *number = 0;
    for (unsigned i = 3; i < 8; i++) {
        const unsigned digit = (unsigned)entry->filename[i] - '0';
        if (digit > 9) {
            return false;
        }
        *number = *number * 10 + digit;
    }
    return true;
}

static bool newer(uint32_t number)
{
    if (!transfer.found) {
        return true;
    }
    // The recorder numbers files independently of leftover root-level copies.
    // Prefer the actual LOGS directory when it contains a log.
    if (transfer.inLogs != transfer.bestInLogs) {
        return transfer.inLogs;
    }
    return number > transfer.bestNumber;
}

static void finishDirectory(void)
{
    afatfs_findLast(transfer.file);
    if (!afatfs_fclose(transfer.file, NULL)) {
        return;
    }
    transfer.file = NULL;
    if (!transfer.inLogs && transfer.logs.filename[0]) {
        transfer.inLogs = true;
        transfer.file = afatfs_openEntryForRead(&transfer.logs);
        if (!transfer.file) {
            result(BB_IO_ERROR);
            return;
        }
        afatfs_findFirst(transfer.file, &transfer.finder);
    } else if (!transfer.found) {
        result(BB_NO_LOG);
    } else {
        transfer.file = afatfs_openEntryForRead(&transfer.best);
        if (transfer.file) {
            transfer.state = READY;
        } else {
            result(BB_IO_ERROR);
        }
    }
}

void blackboxSdExportPoll(timeUs_t now)
{
    if (transfer.state == IDLE) {
        return;
    }
    if (transfer.state == CLOSING || !exportAllowed() || !filesystemReady()
        || (timeUs_t)(now - transfer.lastRequest) >= BB_EXPORT_IDLE_US) {
        closeTransfer();
        return;
    }
    if ((transfer.state == OPEN_ROOT || transfer.state == SCAN)
        && (timeUs_t)(now - transfer.started) >= BB_EXPORT_SCAN_LIMIT_US) {
        result(BB_IO_ERROR);
        return;
    }
    if (transfer.state == OPEN_ROOT) {
        transfer.file = afatfs_openRootForRead();
        if (transfer.file) {
            afatfs_findFirst(transfer.file, &transfer.finder);
            transfer.state = SCAN;
        }
        return;
    }
    if (transfer.state == SCAN) {
        for (unsigned i = 0; i < BB_EXPORT_ENTRIES_PER_POLL; i++) {
            fatDirectoryEntry_t *entry;
            const afatfsOperationStatus_e status = afatfs_findNext(transfer.file, &transfer.finder, &entry);
            if (status == AFATFS_OPERATION_FAILURE) {
                result(BB_IO_ERROR);
                return;
            }
            if (status != AFATFS_OPERATION_SUCCESS) {
                return;
            }
            if (!entry || fat_isDirectoryEntryTerminator(entry)) {
                finishDirectory();
                return;
            }
            if (!transfer.inLogs && (entry->attrib & FAT_FILE_ATTRIBUTE_DIRECTORY)
                && !memcmp(entry->filename, "LOGS       ", FAT_FILENAME_LENGTH)) {
                transfer.logs = *entry;
            }
            uint32_t number;
            if (logfileNumber(entry, &number) && newer(number)) {
                transfer.found = true;
                transfer.bestNumber = number;
                transfer.bestInLogs = transfer.inLogs;
                transfer.best = *entry;
            }
        }
    } else if (transfer.state == READ_CHUNK) {
        transfer.count += afatfs_fread(transfer.file, transfer.chunk + transfer.count, transfer.target - transfer.count);
        if (transfer.count == transfer.target) {
            transfer.state = READY;
        } else if (afatfs_feof(transfer.file)) {
            result(BB_IO_ERROR);
        }
    }
}

// Wire format: op:u8/token:u32le plus offset:u32le for READ. Reply: version:u8/status:u8,
// INFO success adds log number:u32, size:u32, location:u8; READ success adds offset:u32, data[].
bool blackboxSdExportCommand(sbuf_t *request, sbuf_t *reply)
{
    int len = sbufBytesRemaining(request);
    if (len != 5 && len != 9) {
        return false;
    }
    const unsigned op = sbufReadU8(request);
    const uint32_t token = sbufReadU32(request);
    if (op > BB_CLOSE || len != (op == BB_READ ? 9 : 5) || !token) {
        return false;
    }
    const uint32_t offset = op == BB_READ ? sbufReadU32(request) : 0;
    const timeUs_t now = micros();
    bbStatus_e status;
    if (!exportAllowed()) {
        closeTransfer();
        status = BB_DENIED;
    } else if (op == BB_CLOSE && token == transfer.token && transfer.state != IDLE) {
        closeTransfer();
        status = BB_OK;
    } else if (!filesystemReady()) {
        closeTransfer();
        status = BB_UNAVAILABLE;
    } else if (op == BB_START && transfer.state == IDLE) {
        memset(&transfer, 0, sizeof(transfer));
        transfer.token = token;
        transfer.started = transfer.lastRequest = now;
        transfer.state = OPEN_ROOT;
        status = BB_PENDING;
    } else if (transfer.state == IDLE || token != transfer.token) {
        status = transfer.state == IDLE ? BB_SESSION : BB_IN_USE;
    } else {
        transfer.lastRequest = now;
        if (transfer.state == RESULT) {
            status = transfer.result;
        } else if (transfer.state == READ_CHUNK) {
            status = op != BB_READ || offset == transfer.offset ? BB_PENDING : BB_OFFSET;
        } else if (transfer.state != READY || op == BB_START) {
            status = BB_PENDING;
        } else if (op == BB_INFO) {
            status = BB_OK;
        } else if (transfer.count && offset == transfer.offset) {
            status = BB_OK; // Allow retransmission of the last chunk without seeking.
        } else if (offset != transfer.offset + transfer.count || offset >= transfer.best.fileSize) {
            status = BB_OFFSET;
        } else {
            transfer.offset = offset;
            transfer.count = 0;
            const uint32_t remaining = transfer.best.fileSize - offset;
            transfer.target = remaining < BB_EXPORT_CHUNK ? remaining : BB_EXPORT_CHUNK;
            transfer.state = READ_CHUNK;
            status = BB_PENDING;
        }
    }
    sbufWriteU8(reply, BB_EXPORT_VERSION);
    sbufWriteU8(reply, status);
    if (status == BB_OK && op == BB_INFO) {
        sbufWriteU32(reply, transfer.bestNumber);
        sbufWriteU32(reply, transfer.best.fileSize);
        sbufWriteU8(reply, transfer.bestInLogs);
    } else if (status == BB_OK && op == BB_READ) {
        sbufWriteU32(reply, transfer.offset);
        sbufWriteData(reply, transfer.chunk, transfer.count);
    }
    return true;
}
#endif
