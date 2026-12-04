#include <string.h>
#include "policy_bank.h"
#include "column_head.h"

enum { QUERY, BEGIN, CHUNK, COMMIT, RESTORE, SELECT_ROUTE, READ_ROUTE, BEGIN_DIRECT, QUERY_DIRECT };
enum { DEFAULT, RECEIVING, LOADED, FAILED };
enum { OK, LOCK_REQUIRED, BAD_LAYOUT, BAD_SESSION, BAD_OFFSET, BAD_DATA, BAD_CRC };
#define BUILTIN_POINT UINT32_C(0xf5ee0e62)
#define BUILTIN_COLUMN UINT32_C(0x60b5d615)
typedef struct {
    uint32_t model, expected, crc, offset, session;
    unsigned phase;
} bank_t;
static bank_t banks[2];
static unsigned route;
static bool columnDirect;
bool policyBankColumnDirect(void) { return columnDirect; }
float columnReference[4];
unsigned policyBankRoute(void) { return route; }
bool pointBankActive;
float pointBankWeights[POINT_BYTES / 4] __attribute__((section(".DMA_RW"), aligned(32)));
float pointBankReferences[REFERENCE_BYTES / 4];

bool policyBankPointReady(void) { return banks[0].phase == DEFAULT || banks[0].phase == LOADED; }
uint32_t policyBankColumnModel(void)
{
    return banks[1].phase == LOADED ? banks[1].model : (banks[1].phase == DEFAULT && columnWeightsReady() ? BUILTIN_COLUMN : 0);
}

static uint32_t crcUpdate(uint32_t crc, const uint8_t *data, unsigned size)
{
    while (size--) {
        crc ^= *data++;
        for (unsigned bit = 0; bit < 8; ++bit) crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0xedb88320u);
    }
    return crc;
}

static uint8_t *storage(unsigned id, uint32_t offset)
{
    if (id == POLICY_COLUMN) {
        unsigned start = columnDirect ? COLUMN_BYTES - COLUMN_DIRECT_BYTES : 0;
        return columnBankData() + start + offset;
    }
    if (offset < POINT_BYTES) return (uint8_t *)pointBankWeights + offset;
    return (uint8_t *)pointBankReferences + offset - POINT_BYTES;
}

static unsigned receiveChunk(bank_t *b, unsigned id, const uint8_t *data, unsigned n, uint32_t offset, uint32_t size)
{
    if (!n || n % 4 || offset % 4 || offset > b->offset || offset > size || n > size-offset) return BAD_OFFSET;
    unsigned first = n;
    if (id == POLICY_POINT && offset < POINT_BYTES && first > POINT_BYTES-offset) first = POINT_BYTES-offset;
    if (offset < b->offset) {
        if (n > b->offset-offset || memcmp(storage(id, offset), data, first)
            || (first < n && memcmp(storage(id, offset+first), data+first, n-first))) return BAD_OFFSET;
        return OK;
    }
    for (unsigned i = 0; i < n; i += 4) {
        uint32_t bits;
        memcpy(&bits, data+i, 4);
        if ((bits & 0x7f800000u) == 0x7f800000u) return BAD_DATA;
    }
    memcpy(storage(id, offset), data, first);
    if (first < n) memcpy(storage(id, offset+first), data+first, n-first);
    b->crc = crcUpdate(b->crc, data, n);
    b->offset += n;
    return OK;
}

static void reset(unsigned id)
{
    if (route == id) {
        route = 0;
        policyShadowBankReset();
    }
    if (id == POLICY_POINT) {
        pointBankActive = false;
        policyShadowBankReset();
    } else {
        columnShadowBankReset();
        columnLegacyReset();
    }
}

bool policyBankColumnManaged(void) { return banks[1].phase != DEFAULT; }

bool policyBankCommand(sbuf_t *in, sbuf_t *out, bool armed)
{
    if (sbufBytesRemaining(in) < 4 || sbufBytesRemaining(out) < 28) return false;
    const unsigned version = sbufReadU8(in), id = sbufReadU8(in), op = sbufReadU8(in), reserved = sbufReadU8(in);
    if (version != 1 || reserved || id < POLICY_POINT || id > POLICY_COLUMN) return false;
    bank_t *b = &banks[id-1];
    uint32_t size = id == POLICY_POINT ? POINT_BYTES+REFERENCE_BYTES : (columnDirect ? COLUMN_DIRECT_BYTES : COLUMN_BYTES);
    unsigned error = OK;
    const bool routeReply = op == READ_ROUTE || op == SELECT_ROUTE;
    if (routeReply && sbufBytesRemaining(out) < 32) return false;
    if (op != QUERY && op != READ_ROUTE && op != QUERY_DIRECT && armed) {
        error = LOCK_REQUIRED;
    } else if (op == READ_ROUTE && !sbufBytesRemaining(in)) {
        // State follows the worker chosen by the flight controller.
    } else if (op == SELECT_ROUTE && sbufBytesRemaining(in) == (id == POLICY_COLUMN ? 24 : 8)) {
        uint32_t model = sbufReadU32(in), crc = sbufReadU32(in);
        if (b->phase != LOADED || model != b->model || crc != b->expected) {
            error = BAD_SESSION;
        } else {
            float ref[4];
            if (id == POLICY_COLUMN) {
                sbufReadData(in, ref, sizeof(ref));
                for (unsigned i = 0; i < 4; ++i) {
                    if (!(ref[i] >= 0 && ref[i] <= 1)) error = BAD_DATA;
                }
            }
            if (error == OK && (route != id ||
                (id == POLICY_COLUMN && memcmp(columnReference, ref, sizeof(ref))))) {
                policyShadowBankReset();
                columnShadowBankReset();
                if (id == POLICY_COLUMN) memcpy(columnReference, ref, sizeof(ref));
                route = id;
            }
        }
    } else if ((op == QUERY || (op == QUERY_DIRECT && id == POLICY_COLUMN)) && sbufBytesRemaining(in) == 0) {
        // Readback is allowed in flight.
    } else if ((op == BEGIN || (id == POLICY_COLUMN && op == BEGIN_DIRECT)) && sbufBytesRemaining(in) == 12) {
        const uint32_t model = sbufReadU32(in), expected = sbufReadU32(in), bytes = sbufReadU32(in);
        const uint32_t requestedSize = id == POLICY_POINT ? POINT_BYTES+REFERENCE_BYTES :
            (op == BEGIN_DIRECT ? COLUMN_DIRECT_BYTES : COLUMN_BYTES);
        if (!model || bytes != requestedSize) error = BAD_LAYOUT;
        else if ((b->phase != RECEIVING && b->phase != LOADED) || b->model != model ||
                 b->expected != expected || size != requestedSize) {
            reset(id);
            size = requestedSize;
            if (id == POLICY_COLUMN) columnDirect = op == BEGIN_DIRECT;
            b->session++;
            b->phase = RECEIVING;
            b->model = model;
            b->expected = expected;
            b->crc = UINT32_MAX;
            b->offset = 0;
        }
    } else if (op == RESTORE && !sbufBytesRemaining(in)) {
        reset(id);
        if (id == POLICY_COLUMN) {
            columnDirect = false;
            size = COLUMN_BYTES;
        }
        b->phase = DEFAULT;
        b->model = b->offset = b->expected = 0;
        b->session++;
    } else if ((op == CHUNK || op == COMMIT) && sbufBytesRemaining(in) >= 4) {
        const uint32_t session = sbufReadU32(in);
        if (session != b->session || (b->phase != RECEIVING && !(op == COMMIT && b->phase == LOADED))) error = BAD_SESSION;
        else if (op == CHUNK && sbufBytesRemaining(in) >= 8) {
            const uint32_t offset = sbufReadU32(in);
            error = receiveChunk(b,id,sbufConstPtr(in),sbufBytesRemaining(in),offset,size);
        } else if (op == COMMIT && !sbufBytesRemaining(in)) {
            if (b->offset != size) error = BAD_OFFSET;
            else if (~b->crc != b->expected) {
                error = BAD_CRC;
                b->phase = FAILED;
            } else {
                b->phase = LOADED;
                if (id == POLICY_POINT) pointBankActive = true;
            }
        } else error = BAD_LAYOUT;
    } else error = BAD_LAYOUT;
    uint32_t active = id == POLICY_COLUMN ? policyBankColumnModel() :
        (b->phase == LOADED ? b->model : (b->phase == DEFAULT ? BUILTIN_POINT : 0));
    sbufWriteU8(out,1);
    sbufWriteU8(out,id);
    sbufWriteU8(out,b->phase);
    sbufWriteU8(out,error);
    sbufWriteU32(out,active);
    sbufWriteU32(out,b->model);
    sbufWriteU32(out,b->expected);
    sbufWriteU32(out,b->offset);
    sbufWriteU32(out,b->session);
    sbufWriteU32(out,size);
    if (routeReply) sbufWriteU32(out,route);
    return true;
}

