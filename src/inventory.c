#include "inventory.h"

#include <string.h>
#include "canfd_protocol.h"

typedef struct {
    uint64_t data_cycles;
    uint64_t null_cycles;
    uint16_t id;
    uint8_t len_words;
    uint8_t flags;
} inventory_entry_t;

typedef struct {
    uint8_t slot_of[2048];                  // frame ID -> slot + 1, 0 = not seen
    inventory_entry_t entries[INVENTORY_SLOTS];
    uint8_t used;
    bool full;
} inventory_bucket_t;

#define BUCKET_COUNT 3
static inventory_bucket_t buckets[BUCKET_COUNT];

static inventory_bucket_t *bucket_for(uint8_t source)
{
    switch (source) {
    case FWD_SRC_VEHICLE: return &buckets[0];
    case FWD_SRC_ECU: return &buckets[1];
    case FWD_SRC_BYPASS: return &buckets[2];
    default: return NULL;
    }
}

bool inventory_source_valid(uint8_t source)
{
    return bucket_for(source) != NULL;
}

void inventory_record(uint8_t source, uint16_t frame_id, uint8_t cycle, uint8_t len_words, bool null_frame)
{
    inventory_bucket_t *b = bucket_for(source);
    if (b == NULL || frame_id == 0 || frame_id > 2047) {
        return;
    }
    uint8_t slot = b->slot_of[frame_id];
    inventory_entry_t *e;
    if (slot == 0) {
        if (b->used >= INVENTORY_SLOTS) {
            b->full = true;
            return;
        }
        e = &b->entries[b->used];
        memset(e, 0, sizeof(*e));
        e->id = frame_id;
        e->len_words = len_words;
        b->used++;
        b->slot_of[frame_id] = b->used;
    } else {
        e = &b->entries[slot - 1];
        // Null frames may report a different length on some nodes; only compare data frames.
        if (!null_frame && e->len_words != len_words) {
            if (e->data_cycles != 0) {
                e->flags |= INVENTORY_ENTRY_LEN_CHANGED;
            }
            e->len_words = len_words;
        }
    }
    uint64_t bit = 1ull << (cycle & 0x3F);
    if (null_frame) {
        e->null_cycles |= bit;
    } else {
        e->data_cycles |= bit;
    }
}

void inventory_clear(void)
{
    memset(buckets, 0, sizeof(buckets));
}

uint16_t inventory_count(uint8_t source)
{
    inventory_bucket_t *b = bucket_for(source);
    return b ? b->used : 0;
}

static void put_u64(uint8_t *p, uint64_t v)
{
    for (int i = 0; i < 8; i++) {
        p[i] = (uint8_t)(v >> (8 * i));
    }
}

uint8_t inventory_build_frame(uint8_t source, uint16_t *next_id, uint8_t out[64])
{
    memset(out, 0, 64);
    inventory_bucket_t *b = bucket_for(source);
    uint8_t count = 0;
    uint16_t id = *next_id == 0 ? 1 : *next_id;
    out[0] = source;
    if (b != NULL) {
        for (; id <= 2047 && count < INVENTORY_ENTRIES_PER_FRAME; id++) {
            uint8_t slot = b->slot_of[id];
            if (slot == 0) {
                continue;
            }
            const inventory_entry_t *e = &b->entries[slot - 1];
            uint8_t *p = out + 3 + count * INVENTORY_ENTRY_SIZE;
            p[0] = (uint8_t)e->id;
            p[1] = (uint8_t)(e->id >> 8);
            p[2] = e->len_words;
            p[3] = e->flags;
            put_u64(p + 4, e->data_cycles);
            put_u64(p + 12, e->null_cycles);
            count++;
        }
        // Is there anything left at or beyond id?
        while (id <= 2047 && b->slot_of[id] == 0) {
            id++;
        }
        if (b->full) {
            out[1] |= INVENTORY_FLAG_TABLE_FULL;
        }
    }
    if (b == NULL || id > 2047) {
        out[1] |= INVENTORY_FLAG_LAST_PAGE;
        *next_id = 0;
    } else {
        *next_id = id;
    }
    out[2] = count;
    return count;
}
