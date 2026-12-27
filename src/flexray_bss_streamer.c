#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/clocks.h"
#include "hardware/structs/sio.h"
#include "pico/multicore.h"

#include <string.h>

#include "flexray_bss_streamer.pio.h"
#include "flexray_bss_streamer.h"
#include "flexray_forwarder_with_injector.h"
#include "flexray_frame.h"
#include "rx_parse.h"

// ===================== FR1/FR2 (primary) stream state =====================
uint dma_data_from_fr1_chan;
uint dma_data_from_fr2_chan;
static uint dma_rearm_fr1_chan;
static uint dma_rearm_fr2_chan;

static PIO streamer_pio;
static uint streamer_sm_fr1;
static uint streamer_sm_fr2;

volatile uint8_t fr1_ring_buffer[FR1_RING_SIZE_BYTES] __attribute__((aligned(FR1_RING_SIZE_BYTES)));
volatile uint8_t fr2_ring_buffer[FR2_RING_SIZE_BYTES] __attribute__((aligned(FR2_RING_SIZE_BYTES)));

static volatile uint32_t fr1_prev_write_idx = 0;
static volatile uint32_t fr2_prev_write_idx = 0;
// Where each side's next frame starts, found by frame length (rx_frame_end_header), not by when the interrupt ran
static uint32_t fr1_frame_start = 0;
static uint32_t fr2_frame_start = 0;

// ===================== Shared state =====================
#define DMA_BLOCK_COUNT_BYTES  (4096u | 0x10000000) // self trigger

volatile uint32_t irq_counter = 0;
volatile uint32_t irq_handler_call_count = 0;

volatile void *buffer_addresses[2] = {
    (void *)fr1_ring_buffer,
    (void *)fr2_ring_buffer};

volatile int dma_inject_chan_to_fr1 = -1;
volatile int dma_inject_chan_to_fr2 = -1;

volatile uint32_t current_buffer_index = 0;

static inline uint32_t dma_ring_write_idx(uint dma_chan, volatile uint8_t *ring_base, uint32_t ring_mask)
{
    uint32_t wa = dma_channel_hw_addr(dma_chan)->write_addr;
    return (wa - (uint32_t)(uintptr_t)ring_base) & ring_mask;
}

// Read-only accessors for the raw live ring buffers (fr2 = false: FR1 receiver, true: FR2 receiver)
uint32_t __time_critical_func(streamer_prev_write_idx)(bool fr2)
{
    return fr2 ? fr2_prev_write_idx : fr1_prev_write_idx;
}

uint32_t __time_critical_func(streamer_current_write_idx)(bool fr2)
{
    return fr2 ? dma_ring_write_idx(dma_data_from_fr2_chan, fr2_ring_buffer, FR2_RING_MASK)
               : dma_ring_write_idx(dma_data_from_fr1_chan, fr1_ring_buffer, FR1_RING_MASK);
}

uint8_t __time_critical_func(streamer_read_byte)(bool fr2, uint32_t idx)
{
    return fr2 ? fr2_ring_buffer[idx & FR2_RING_MASK] : fr1_ring_buffer[idx & FR1_RING_MASK];
}

// ===================== Cross-core notification ring =====================
#define NOTIFY_RING_SIZE 1024u
static volatile uint32_t notify_ring[NOTIFY_RING_SIZE];
static volatile uint16_t notify_head = 0;
static volatile uint16_t notify_tail = 0;
static volatile uint32_t notify_dropped = 0;

static volatile uint16_t current_frame_id = 0;
static volatile uint8_t current_cycle_count = 0;

void notify_queue_init(void)
{
    notify_head = 0;
    notify_tail = 0;
    notify_dropped = 0;
}

static inline bool notify_queue_push(uint32_t value)
{
    uint16_t head = notify_head;
    uint16_t next = (uint16_t)((head + 1u) & (NOTIFY_RING_SIZE - 1u));
    if (next == notify_tail)
    {
        notify_dropped++;
        return false;
    }
    notify_ring[head] = value;
    notify_head = next;
    __sev();
    return true;
}

bool notify_queue_pop(uint32_t *encoded)
{
    uint16_t tail = notify_tail;
    if (tail == notify_head)
    {
        return false;
    }
    *encoded = notify_ring[tail];
    notify_tail = (uint16_t)((tail + 1u) & (NOTIFY_RING_SIZE - 1u));
    return true;
}

uint32_t notify_queue_dropped(void)
{
    return notify_dropped;
}

// ===================== FR1/FR2 IRQ handler =====================
void __time_critical_func(streamer_irq0_handler)(void)
{
    uint32_t start_idx = 0;

    irq_handler_call_count++;
    pio_interrupt_clear(streamer_pio, 3);

    uint32_t fr1_idx_now = dma_ring_write_idx(dma_data_from_fr1_chan, fr1_ring_buffer, FR1_RING_MASK);
    uint32_t fr2_idx_now = dma_ring_write_idx(dma_data_from_fr2_chan, fr2_ring_buffer, FR2_RING_MASK);

    bool fr1_advanced = (fr1_idx_now != fr1_prev_write_idx);
    bool fr2_advanced = (fr2_idx_now != fr2_prev_write_idx);

    uint32_t idx = 0;
    bool is_fr2 = false;

    if (fr1_advanced && !fr2_advanced)
    {
        start_idx = fr1_prev_write_idx;
        idx = fr1_idx_now;
        fr1_prev_write_idx = fr1_idx_now;
    }
    else if (!fr1_advanced && fr2_advanced)
    {
        start_idx = fr2_prev_write_idx;
        idx = fr2_idx_now;
        is_fr2 = true;
        fr2_prev_write_idx = fr2_idx_now;
    }
    else
    {
        uint32_t fr1_delta = (fr1_idx_now - fr1_prev_write_idx) & FR1_RING_MASK;
        uint32_t fr2_delta = (fr2_idx_now - fr2_prev_write_idx) & FR2_RING_MASK;
        if (fr2_delta > fr1_delta)
        {
            start_idx = fr2_prev_write_idx;
            idx = fr2_idx_now;
            is_fr2 = true;
            fr2_prev_write_idx = fr2_idx_now;
        }
        else
        {
            start_idx = fr1_prev_write_idx;
            idx = fr1_idx_now;
            fr1_prev_write_idx = fr1_idx_now;
        }
    }

    {
        volatile uint8_t *ring_base = is_fr2 ? fr2_ring_buffer : fr1_ring_buffer;
        uint32_t ring_mask = is_fr2 ? FR2_RING_MASK : FR1_RING_MASK;

        uint8_t header[5];
        uint32_t *frame_start = is_fr2 ? &fr2_frame_start : &fr1_frame_start;
        // Every complete frame since the last interrupt; the last is the one that just ended. Run late, this
        // interrupt can already see the start of the next frame, which by length isn't complete yet.
        uint8_t h[5];
        bool found = false;
        while (rx_frame_end_header(ring_base, ring_mask, frame_start, idx, h)) {
            for (uint32_t i = 0; i < 5; i++) header[i] = h[i];   // no library call in this interrupt
            found = true;
        }
        if (!found) {
            // no valid frame where one should start (e.g. after a bus error): resync to this interrupt
            for (uint32_t i = 0; i < 5; i++) {
                header[i] = ring_base[(start_idx + i) & ring_mask];
            }
            *frame_start = idx;
        }
        current_frame_id = (uint16_t)(((uint16_t)(header[0] & 0x07) << 8) | header[1]);
        current_cycle_count = (uint8_t)(header[4] & 0x3F);

        // Adjacency-triggered injection arms at the end of a channel's trigger frame.
        injection_on_frame_end(header);
    }

    uint32_t encoded = notify_encode(is_fr2, 0, ((irq_counter++) & 0x3FFFF), (uint16_t)idx);
    (void)notify_queue_push(encoded);
}

// ===================== FR1/FR2 setup =====================
void setup_stream(PIO pio,
                  uint rx_pin_from_fr1, uint tx_en_pin_to_fr2,
                  uint rx_pin_from_fr2, uint tx_en_pin_to_fr1)
{
    streamer_pio = pio;

    uint offset = pio_add_program(pio, &flexray_bss_streamer_program);
    uint sm_fr1 = pio_claim_unused_sm(pio, true);
    uint sm_fr2 = pio_claim_unused_sm(pio, true);

    streamer_sm_fr1 = sm_fr1;
    streamer_sm_fr2 = sm_fr2;

    flexray_bss_streamer_program_init(pio, sm_fr1, offset, rx_pin_from_fr1, tx_en_pin_to_fr2);
    flexray_bss_streamer_program_init(pio, sm_fr2, offset, rx_pin_from_fr2, tx_en_pin_to_fr1);
    dma_data_from_fr1_chan = dma_claim_unused_channel(true);
    dma_data_from_fr2_chan = dma_claim_unused_channel(true);
    dma_channel_config dma_c_fr1 = dma_channel_get_default_config(dma_data_from_fr1_chan);
    dma_channel_config dma_c_fr2 = dma_channel_get_default_config(dma_data_from_fr2_chan);
    channel_config_set_transfer_data_size(&dma_c_fr1, DMA_SIZE_8);
    channel_config_set_transfer_data_size(&dma_c_fr2, DMA_SIZE_8);
    channel_config_set_read_increment(&dma_c_fr1, false);
    channel_config_set_read_increment(&dma_c_fr2, false);
    channel_config_set_write_increment(&dma_c_fr1, true);
    channel_config_set_write_increment(&dma_c_fr2, true);
    channel_config_set_dreq(&dma_c_fr1, pio_get_dreq(pio, sm_fr1, false));
    channel_config_set_dreq(&dma_c_fr2, pio_get_dreq(pio, sm_fr2, false));

    uint8_t fr1_ring_bits = 0;
    if (FR1_RING_SIZE_BYTES > 1)
    {
        fr1_ring_bits = 32 - __builtin_clz(FR1_RING_SIZE_BYTES - 1);
    }
    channel_config_set_ring(&dma_c_fr1, true, fr1_ring_bits);

    uint8_t fr2_ring_bits = 0;
    if (FR2_RING_SIZE_BYTES > 1)
    {
        fr2_ring_bits = 32 - __builtin_clz(FR2_RING_SIZE_BYTES - 1);
    }
    channel_config_set_ring(&dma_c_fr2, true, fr2_ring_bits);
    dma_rearm_fr1_chan = dma_claim_unused_channel(true);
    dma_rearm_fr2_chan = dma_claim_unused_channel(true);
    channel_config_set_chain_to(&dma_c_fr1, dma_rearm_fr1_chan);
    channel_config_set_chain_to(&dma_c_fr2, dma_rearm_fr2_chan);

    dma_channel_configure(dma_data_from_fr1_chan, &dma_c_fr1,
                          (void *)fr1_ring_buffer,
                          &pio->rxf[sm_fr1],
                          DMA_BLOCK_COUNT_BYTES,
                          true);
    dma_channel_configure(dma_data_from_fr2_chan, &dma_c_fr2,
                          (void *)fr2_ring_buffer,
                          &pio->rxf[sm_fr2],
                          DMA_BLOCK_COUNT_BYTES,
                          true);

    pio_set_irq0_source_enabled(pio, pis_interrupt3, true);
    irq_set_exclusive_handler(pio_get_irq_num(pio, 0), streamer_irq0_handler);
    irq_set_enabled(pio_get_irq_num(pio, 0), true);

    pio_interrupt_clear(pio, 3);
    pio_interrupt_clear(pio, 7);
    pio_sm_set_enabled(pio, sm_fr1, true);
    pio_sm_set_enabled(pio, sm_fr2, true);
}
