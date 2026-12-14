#ifndef INVENTORY_H
#define INVENTORY_H

#include <stdbool.h>
#include <stdint.h>

// Frame inventory (GET_INVENTORY): which FlexRay frame IDs the box
// has received, per receiver bucket, with a 64-bit bitmap of the cycles that
// carried data and one of the cycles that were null frames.
// See docs/canfd_protocol.md.

// Buckets use the forwarding source codes: FWD_SRC_VEHICLE (FR2), FWD_SRC_ECU
// (FR1), FWD_SRC_BYPASS (side unknown, bus bridged). FWD_SRC_INJECTED has none.
#define INVENTORY_SLOTS          255   // distinct frame IDs tracked per bucket
#define INVENTORY_ENTRIES_PER_FRAME 3
#define INVENTORY_ENTRY_SIZE     20

#define INVENTORY_FLAG_LAST_PAGE  0x01  // header flags
#define INVENTORY_FLAG_TABLE_FULL 0x02
#define INVENTORY_ENTRY_LEN_CHANGED 0x01 // entry flags

// Record one valid frame (null frames included). O(1).
void inventory_record(uint8_t source, uint16_t frame_id, uint8_t cycle, uint8_t len_words, bool null_frame);

// Forget everything (all buckets).
void inventory_clear(void);

// Number of frame IDs recorded in a bucket, 0 for an unknown source.
uint16_t inventory_count(uint8_t source);

bool inventory_source_valid(uint8_t source);

// Fill one 64-byte INVENTORY frame with up to 3 entries for IDs >= *next_id, in
// ascending ID order, and advance *next_id past the last ID written (0 when the
// bucket has nothing beyond it). Returns the number of entries written.
uint8_t inventory_build_frame(uint8_t source, uint16_t *next_id, uint8_t out[64]);

#endif // INVENTORY_H
