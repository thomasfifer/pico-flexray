#ifndef FLEXRAY_BSS_STREAMER_H
#define FLEXRAY_BSS_STREAMER_H

#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "flexray_frame.h"


// --- Global State ---
extern uint dma_data_from_fr1_chan;
extern uint dma_data_from_fr2_chan;

// Ring-ready buffers for FR1/FR2 stream (defined in flexray_bss_streamer.c)
extern volatile uint8_t fr1_ring_buffer[];
extern volatile uint8_t fr2_ring_buffer[];


// Ring sizes for FR1/FR2
#define FR1_RING_SIZE_BYTES   (1u << 12)
#define FR2_RING_SIZE_BYTES   (1u << 12)
#define FR1_RING_MASK         (FR1_RING_SIZE_BYTES - 1)
#define FR2_RING_MASK         (FR2_RING_SIZE_BYTES - 1)


// Address table for automatic buffer switching
extern volatile void *buffer_addresses[2];

// --- Function Prototypes ---
void streamer_irq0_handler(void);

// Setup primary stream (FR1/FR2)
void setup_stream(PIO pio,
                  uint rx_pin_from_fr1, uint tx_en_pin_to_fr2,
                  uint rx_pin_from_fr2, uint tx_en_pin_to_fr1);


// Read-only accessors for FR1's raw live ring buffer
uint32_t streamer_fr1_prev_write_idx(void);
uint32_t streamer_fr1_current_write_idx(void);
void streamer_fr1_read_bytes(uint32_t start, uint8_t *out, uint32_t n);

// --- Cross-core notification ring (single producer on core1 ISR, single consumer on core0) ---
// Encoded format: [31]=is_fr2, [30]=bus(0=FR12,1=FR34), [29:12]=seq(18 bits), [11:0]=ring index
bool notify_queue_pop(uint32_t *encoded);
void notify_queue_init(void);
uint32_t notify_queue_dropped(void);

// Decoded notification info
typedef struct {
    bool is_fr2;        // true if FR2/FR4 side, false if FR1/FR3 side
    uint8_t bus;        // 0 = FR1/FR2, 1 = FR3/FR4
    uint32_t seq;       // 18-bit sequence
    uint16_t end_idx;   // 12-bit ring index (end position)
} notify_info_t;

// Decode encoded notification into structured fields
static inline void notify_decode(uint32_t encoded, notify_info_t *out)
{
    out->is_fr2 = (encoded >> 31) & 0x1;
    out->bus = (uint8_t)((encoded >> 30) & 0x1);
    out->seq = (encoded >> 12) & 0x3FFFF;
    out->end_idx = (uint16_t)(encoded & 0x0FFF);
}

static inline uint32_t notify_encode(bool is_fr2, uint8_t bus, uint32_t seq, uint16_t end_idx)
{
    return ((uint32_t)is_fr2 << 31) | ((uint32_t)(bus & 1u) << 30) | ((seq & 0x3FFFFu) << 12) | (end_idx & 0x0FFF);
}

#endif // FLEXRAY_BSS_STREAMER_H
