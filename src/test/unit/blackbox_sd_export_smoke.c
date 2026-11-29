/* SPDX-License-Identifier: GPL-3.0-or-later */
#include <assert.h>
#include <string.h>
#include "platform.h"
#include "blackbox/blackbox.h"
#include "blackbox/blackbox_sd_export.h"
#include "drivers/sdcard.h"
#include "drivers/time.h"
#include "fc/runtime_config.h"
#include "io/asyncfatfs/asyncfatfs.h"

armingFlag_e armingFlags;
blackboxConfig_t blackboxConfig_System = { .device = BLACKBOX_DEVICE_SDCARD };
static timeUs_t now;
static bool inserted = true, logging, resourceBusy;
static unsigned closes, reads;
static unsigned findCalls;
static fatDirectoryEntry_t root[] = {
    { .filename="LOG09999BFL", .fileSize=64 },
    { .filename="LOGS       ", .attrib=FAT_FILE_ATTRIBUTE_DIRECTORY },
};
static fatDirectoryEntry_t logs[] = {
    { .filename="LOG00008BFL", .fileSize=600 },
    { .filename="LOG00009BFL", .fileSize=0 },
    { .filename="LOG00012TXT", .fileSize=100 },
    { .filename="LOG00007BFL", .fileSize=700 },
};
struct afatfsFile_t { unsigned kind, cursor; };
static struct afatfsFile_t fake;

timeUs_t micros(void) { return now; }
bool sdcard_isInserted(void) { return inserted; }
bool sdcard_isFunctional(void) { return inserted; }
bool blackboxMayEditConfig(void) { return !logging; }
afatfsFilesystemState_e afatfs_getFilesystemState(void) { return AFATFS_FILESYSTEM_STATE_READY; }
afatfsFilePtr_t afatfs_openRootForRead(void) { fake = (struct afatfsFile_t){0}; return &fake; }
afatfsFilePtr_t afatfs_openEntryForRead(const fatDirectoryEntry_t *entry)
{
    fake = (struct afatfsFile_t){ .kind = (entry->attrib & FAT_FILE_ATTRIBUTE_DIRECTORY) ? 1 : 2 };
    if (fake.kind == 2) { assert(entry->fileSize == 600); }
    return &fake;
}
void afatfs_findFirst(afatfsFilePtr_t file, afatfsFinder_t *finder) { (void)file; finder->entryIndex = -1; }
void afatfs_findLast(afatfsFilePtr_t file) { (void)file; }
bool afatfs_fclose(afatfsFilePtr_t file, afatfsCallback_t done)
{
    (void)file;
    (void)done;
    if (resourceBusy) { return false; }
    closes++;
    return true;
}
bool fat_isDirectoryEntryTerminator(fatDirectoryEntry_t *entry) { return !entry->filename[0]; }
afatfsOperationStatus_e afatfs_findNext(afatfsFilePtr_t f, afatfsFinder_t *finder, fatDirectoryEntry_t **entry)
{
    if (++findCalls % 3 == 0) { return AFATFS_OPERATION_IN_PROGRESS; }
    const unsigned i = ++finder->entryIndex;
    *entry = f->kind == 0 ? (i < 2 ? &root[i] : NULL) : (i < 4 ? &logs[i] : NULL);
    return AFATFS_OPERATION_SUCCESS;
}
uint32_t afatfs_fread(afatfsFilePtr_t f, uint8_t *buffer, uint32_t length)
{
    reads++;
    if (length > 83) { length = 83; }
    assert(length <= 600 - f->cursor);
    for (unsigned i = 0; i < length; i++) { buffer[i] = (f->cursor++ * 13) % 251; }
    return length;
}
bool afatfs_feof(afatfsFilePtr_t file) { return file->cursor == 600; }

static uint8_t reply[400];
static sbuf_t invoke(unsigned op, uint32_t token, uint32_t offset)
{
    uint8_t request[9];
    sbuf_t data, out;
    sbufInit(&data, request, request + sizeof(request));
    sbufWriteU8(&data, op);
    sbufWriteU32(&data, token);
    if (op == 2) { sbufWriteU32(&data, offset); }
    sbufSwitchToReader(&data, request);
    sbufInit(&out, reply, reply + sizeof(reply));
    assert(blackboxSdExportCommand(&data, &out));
    sbufSwitchToReader(&out, reply);
    assert(sbufReadU8(&out) == 1);
    return out;
}
static void expect(unsigned op, uint32_t token, uint32_t offset, uint8_t expected)
{
    sbuf_t out = invoke(op, token, offset);
    assert(sbufReadU8(&out) == expected);
}
static void poll(unsigned repeats)
{
    while (repeats--) { now += 10000; blackboxSdExportPoll(now); }
}

int main(void)
{
    armingFlags = ARMED;
    expect(0, 42, 0, 2);
    armingFlags = 0;
    logging = true;
    expect(0, 42, 0, 2);
    logging = false;
    inserted = false;
    expect(0, 42, 0, 3);
    inserted = true;
    expect(0, 42, 0, 1);
    expect(0, 99, 0, 8);
    poll(20);
    sbuf_t out = invoke(1, 42, 0);
    assert(sbufReadU8(&out) == 0 && sbufReadU32(&out) == 8 && sbufReadU32(&out) == 600 && sbufReadU8(&out) == 1);
    expect(2, 42, 256, 6);
    assert(reads == 0);
    for (unsigned off = 0; off < 600; off += 256) {
        expect(2, 42, off, 1);
        expect(2, 42, off + 1, 6);
        poll(8);
        const unsigned beforeRepeat = reads;
        for (unsigned attempt = 0; attempt < 2; attempt++) {
            sbuf_t part = invoke(2, 42, off);
            assert(sbufReadU8(&part) == 0 && sbufReadU32(&part) == off);
            const unsigned count = sbufBytesRemaining(&part);
            assert(count == (off == 512 ? 88 : 256));
            for (unsigned i = 0; i < count; i++) { assert(sbufReadU8(&part) == ((off + i) * 13) % 251); }
        }
        assert(reads == beforeRepeat);
    }
    expect(3, 42, 0, 0);
    assert(closes == 3);
    expect(0, 42, 0, 1);
    poll(20);
    expect(2, 42, 0, 1);
    resourceBusy = true;
    armingFlags = ARMED;
    const unsigned queuedReads = reads;
    poll(1);
    expect(2, 42, 0, 2);
    resourceBusy = false;
    poll(1);
    assert(reads == queuedReads && closes == 6);
    armingFlags = 0;
    expect(1, 42, 0, 5);
    expect(0, 99, 0, 1);
    poll(20);
    now += 3100000;
    poll(1);
    expect(1, 99, 0, 5);
    assert(closes == 9);
    puts("Firmware state machine: SD/arming gates, latest log, partial reads, retry, close, arming cleanup and timeout passed");
    return 0;
}
