#include <stdint.h>
#include <string.h>
#include "hardware/dma.h"
#include "flexray_frame.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/timer.h"
#include "pico/time.h"


#include "flexray_forwarder_with_injector.pio.h"
#include "flexray_forwarder_with_injector.h"
#include "flexray_injector_rules.h"
#include "flexray_bss_streamer.h"

static PIO pio_forwarder_with_injector;
static uint sm_forwarder_with_injector_to_fr1;
static uint sm_forwarder_with_injector_to_fr2;

extern volatile int dma_inject_chan_to_fr1;
extern volatile int dma_inject_chan_to_fr2;
static dma_channel_config injector_to_fr1_dc;
static dma_channel_config injector_to_fr2_dc;

// rules from flexray_injector_rules.h

#define INJECT_FRAME_BYTES (MAX_FRAME_PAYLOAD_BYTES + 8)
#define INJECT_FRAME_PADDED_BYTES ((INJECT_FRAME_BYTES + 3) & ~3)

_Static_assert((INJECT_FRAME_PADDED_BYTES % sizeof(uint32_t)) == 0,
               "DMA frame storage must be padded to 32-bit words");

typedef struct {
    uint8_t valid;  // 1 if data[] is valid
    uint16_t len;    // header + payload bytes + 3 CRC bytes (max 262)
    uint8_t data[INJECT_FRAME_PADDED_BYTES] __attribute__((aligned(4)));
} frame_template_t;

static frame_template_t TEMPLATES[NUM_TRIGGER_RULES];

// Host override storage: small ring to avoid malloc; single-consumer in ISR context
typedef struct {
    uint8_t valid;
    uint16_t id;
    uint8_t mask;
    uint8_t base;
    uint16_t len;
    uint8_t data[MAX_FRAME_PAYLOAD_BYTES + 8];
} host_override_t;

#define HOST_OVERRIDE_CAP 4
static volatile uint32_t host_override_head = 0;
static volatile uint32_t host_override_tail = 0;
static host_override_t host_overrides[HOST_OVERRIDE_CAP];
// Off at boot: the box starts as a pure relay and only injects once the comma
// explicitly enables it (CMD_INJECTOR_ENABLE).
static volatile bool injector_enabled = false;

static inline bool host_override_push(uint16_t id, uint8_t mask, uint8_t base, uint16_t len, const uint8_t *bytes)
{
    uint32_t next_head = (host_override_head + 1u) % HOST_OVERRIDE_CAP;
    if (next_head == host_override_tail) {
        // drop oldest on overflow
        host_override_tail = (host_override_tail + 1u) % HOST_OVERRIDE_CAP;
    }
    host_override_t *slot = &host_overrides[host_override_head];
    slot->id = id;
    slot->mask = mask;
    slot->base = base;
    slot->len = len;
    if (len > sizeof(slot->data)) len = sizeof(slot->data);
    memcpy(slot->data, bytes, len);
    __atomic_store_n(&slot->valid, 1, __ATOMIC_RELEASE);
    host_override_head = next_head;
    return true;
}

static inline bool host_override_try_pop_for(uint16_t id, uint8_t cycle_count, uint8_t *out)
{
    uint32_t t = host_override_tail;
    while (t != host_override_head) {
        host_override_t *slot = &host_overrides[t];
        uint8_t v = __atomic_load_n(&slot->valid, __ATOMIC_ACQUIRE);
        if (v && slot->id == id && (uint8_t)(cycle_count & slot->mask) == slot->base) {
            memcpy(out, slot->data, slot->len);
            // invalidate and advance tail to this+1
            slot->valid = 0;
            host_override_tail = (t + 1u) % HOST_OVERRIDE_CAP;
            return true;
        }
        t = (t + 1u) % HOST_OVERRIDE_CAP;
    }
    return false;
}

static inline int find_cache_slot_for_id(uint16_t id, uint8_t cycle_count) {
    for (int i = 0; i < (int)NUM_TRIGGER_RULES; i++) {
        if (INJECT_TRIGGERS[i].target_id == id && (uint8_t)(cycle_count & INJECT_TRIGGERS[i].cycle_mask) == INJECT_TRIGGERS[i].cycle_base) return i;
    }
    return -1;
}

void try_cache_last_target_frame(uint16_t frame_id, uint8_t cycle_count, uint16_t frame_len, uint8_t *captured_bytes)
{
    int slot = find_cache_slot_for_id(frame_id, cycle_count);
    if (slot < 0){
        return;
    }

    const trigger_rule_t *rule = &INJECT_TRIGGERS[slot];
    if ((uint8_t)(cycle_count & rule->cycle_mask) != rule->cycle_base){
        return;
    }

    if (frame_len > sizeof(TEMPLATES[slot].data)) {
        return;
    }
    memcpy(TEMPLATES[slot].data, captured_bytes, frame_len);
    TEMPLATES[slot].len = (uint16_t)frame_len;
    TEMPLATES[slot].valid = 1;
}

static void fix_cycle_count(uint8_t *full_frame, uint8_t cycle_count)
{
    // set full_frame[4] low 6 bits to cycle_count
    full_frame[4] = (full_frame[4] & 0b11000000) | (cycle_count & 0x3F);
}

static void fix_e2e_payload(uint8_t *e2e_start_offset, uint8_t init_value, uint8_t len)
{
    // advance e2e alive counter lower nibble
    uint8_t nibble = (e2e_start_offset[1] & 0x0F) + 1;
    if (nibble == 0x0F) {
        nibble = 0;
    }
    e2e_start_offset[1] = (e2e_start_offset[1] & 0xF0) | (nibble & 0x0F);
    e2e_start_offset[0] = calculate_autosar_e2e_crc8(e2e_start_offset+1, init_value, len);
}

static void inject_frame(uint8_t *full_frame, uint16_t injector_payload_length, uint8_t direction)
{
    uint sm;
    int dma_chan;

    switch (direction) {
    case INJECT_DIRECTION_TO_FR1:
        sm = sm_forwarder_with_injector_to_fr1;
        dma_chan = dma_inject_chan_to_fr1;
        break;
    case INJECT_DIRECTION_TO_FR2:
        sm = sm_forwarder_with_injector_to_fr2;
        dma_chan = dma_inject_chan_to_fr2;
        break;
    default:
        return;
    }

    pio_sm_put(pio_forwarder_with_injector, sm, injector_payload_length - 1);
    dma_channel_set_read_addr((uint)dma_chan, (const void *)full_frame, false);
    dma_channel_set_trans_count((uint)dma_chan, (injector_payload_length + 3) / 4, true);
}

// flexray_frame_t dummy_frame;
// always fetch cache before store new value
uint8_t replace_bytes[254];
void __time_critical_func(try_inject_frame)(uint16_t frame_id, uint8_t cycle_count)
{
    if (!injector_enabled) {
        return;
    }
    // Find any trigger where current frame is the "previous" id
    for (int i = 0; i < (int)NUM_TRIGGER_RULES; i++) {
        if (INJECT_TRIGGERS[i].trigger_id != frame_id){
            continue;
        }
        if ((uint8_t)(cycle_count & INJECT_TRIGGERS[i].cycle_mask) != INJECT_TRIGGERS[i].cycle_base){
            continue;
        }

        int target_slot = find_cache_slot_for_id(INJECT_TRIGGERS[i].target_id, cycle_count);
        if (target_slot < 0){
            continue;
        }

        frame_template_t *tpl = &TEMPLATES[target_slot];
        uint8_t *tpl_payload = tpl->data+5;
        if (!tpl->valid || tpl->len < 8){
            continue;
        }

        bool has_data = host_override_try_pop_for(INJECT_TRIGGERS[i].target_id, cycle_count, replace_bytes);
        if (!has_data) {
            continue;
        }

        memcpy(tpl_payload+INJECT_TRIGGERS[i].replace_offset, replace_bytes, INJECT_TRIGGERS[i].replace_len);
    
        fix_e2e_payload(tpl_payload+INJECT_TRIGGERS[i].e2e_offset, INJECT_TRIGGERS[i].e2e_init_value, INJECT_TRIGGERS[i].e2e_len);
        fix_cycle_count(tpl->data, cycle_count);
        fix_flexray_frame_crc(tpl->data, tpl->len);
        inject_frame(tpl->data, tpl->len, INJECT_TRIGGERS[i].direction);
        break; // fire once per triggering frame
        
    }
}

static void setup_inject_dma_channel(volatile int *chan, dma_channel_config *dc, uint sm)
{
    *chan = (int)dma_claim_unused_channel(true);
    *dc = dma_channel_get_default_config((uint)*chan);
    channel_config_set_transfer_data_size(dc, DMA_SIZE_32);
    channel_config_set_bswap(dc, true);
    channel_config_set_read_increment(dc, true);
    channel_config_set_write_increment(dc, false);
    channel_config_set_dreq(dc, pio_get_dreq(pio_forwarder_with_injector, sm, true));
    dma_channel_set_config((uint)*chan, dc, false);
    dma_channel_set_write_addr((uint)*chan, (void *)&pio_forwarder_with_injector->txf[sm], false);
}

static void setup_dma(void){
    setup_inject_dma_channel(&dma_inject_chan_to_fr1, &injector_to_fr1_dc, sm_forwarder_with_injector_to_fr1);
    setup_inject_dma_channel(&dma_inject_chan_to_fr2, &injector_to_fr2_dc, sm_forwarder_with_injector_to_fr2);
}

bool injector_submit_override(uint16_t id, uint8_t base, uint16_t len, const uint8_t *bytes)
{
    // Host should provide only the replacement slice, not a full frame.
    // Match the provided id/base against a trigger rule's target_id/cycle_base
    // and enforce len == rule->replace_len. We use the rule's cycle_mask/cycle_base.
    if (bytes == NULL) {
        return false;
    }

    if (len < 1 || len > MAX_FRAME_PAYLOAD_BYTES+1) {
        return false;
    }

    uint8_t crc = calculate_autosar_e2e_crc8(bytes+1, 0xf1, len-1);
    if (crc != bytes[0]) {
        return false;
    }

    const trigger_rule_t *matched_rule = NULL;
    for (int i = 0; i < (int)NUM_TRIGGER_RULES; i++) {
        if (INJECT_TRIGGERS[i].target_id == id && INJECT_TRIGGERS[i].cycle_base == base) {
            matched_rule = &INJECT_TRIGGERS[i];
            break;
        }
    }
    if (matched_rule == NULL) {
        return false;
    }
    len = len - 1 - matched_rule->replace_offset;

    if (len != matched_rule->replace_len) {
        return false;
    }
    // bytes+1: skip the first byte, which is the cycle count
    return host_override_push(id, matched_rule->cycle_mask, matched_rule->cycle_base, matched_rule->replace_len, bytes + 1 + matched_rule->replace_offset);
}

void injector_set_enabled(bool enabled)
{
    injector_enabled = enabled;
}

bool injector_is_enabled(void)
{
    return injector_enabled;
}

// ===========================================================================
// Generic, live-header-triggered injection channels
//
#ifndef INJECT_SPLICE_OFFSET_BYTES
#define INJECT_SPLICE_OFFSET_BYTES 8
#endif
// Fixed number of CPU cycles (expressed here in byte-times at 10Mbit/s)
// between the poll task's "enough bytes are available" check succeeding and
// inject_frame() actually executing.
#ifndef INJECT_TIMING_COMPENSATION_BYTES
#define INJECT_TIMING_COMPENSATION_BYTES 1
#endif
// Generous upper bound on "bytes available since boundary" before treating
// the boundary pointer as stale (see streamer_irq0_handler's FR1/FR2
// fairness caveat). Must clear INJECT_SPLICE_OFFSET_BYTES with margin.
#define INJECT_MAX_PLAUSIBLE_GAP ((uint32_t)((5 + INJECT_SPLICE_OFFSET_BYTES) * 3))
// Upper bound on the wait for the splice point to arrive (normally a handful
// of us at 10Mbit/s) -- purely a safety net against a stalled/disconnected
// bus mid-frame spinning core1 forever.
#define INJECT_SPLICE_WAIT_TIMEOUT_US 200
// A submitted payload override not consumed within this window is discarded
#define INJECT_OVERRIDE_TIMEOUT_US 50000

typedef struct {
    // --- Runtime config (set by injection_channel_configure()) ---
    bool configured;
    uint16_t target_id;
    uint8_t source_mask;   // FROM_FR1 / FROM_FR2 / ... -- which side counts as "genuine"
    uint8_t direction;     // INJECT_DIRECTION_TO_FR1..4 -- which side to inject the spoofed copy onto
    uint8_t cycle_mask;
    uint8_t cycle_base;
    bool gate_enabled;
    uint8_t gate_byte_offset;
    uint8_t gate_mask;
    uint8_t gate_expect;

    // --- Cached context from genuine observed traffic (injection_channel_observe_frame) ---
    bool template_valid;
    uint8_t template_header[5];
    uint16_t template_payload_len;
    uint8_t template_payload[MAX_FRAME_PAYLOAD_BYTES];

    // --- Host-submitted payload override (injection_channel_submit_payload) ---
    bool override_valid;
    uint16_t override_len;
    uint8_t override_payload[MAX_FRAME_PAYLOAD_BYTES];
    uint32_t override_submit_time_us;

    // --- Scratch buffers, per-channel to avoid a fast-firing channel's DMA
    // transfer racing a different channel's build of the same shared buffer.
    uint8_t build_buf[5 + MAX_FRAME_PAYLOAD_BYTES + 3];
    uint8_t inject_ready[MAX_FRAME_PAYLOAD_BYTES + 3] __attribute__((aligned(4)));

    // --- Last injected frame, published to core0 for forwarding to the comma
    // (seqlock: odd fired_seq = core1 mid-write) ---
    volatile uint32_t fired_seq;
    uint16_t fired_len;
    uint8_t fired_frame[5 + MAX_FRAME_PAYLOAD_BYTES + 3];

    // --- Diagnostics ---
    uint32_t id_match_count;
    uint32_t full_match_count;
    uint32_t not_armed_count;
    uint32_t inject_fire_count;
    uint32_t last_fire_time_us;
    bool last_fire_time_valid;
} injection_channel_state_t;

static injection_channel_state_t injection_channels[MAX_INJECTION_CHANNELS];

// Stages common to every channel, before a frame_id match narrows things
// down to a specific one -- see injection_poll_task().
static volatile uint32_t injection_boundary_count = 0;
static volatile uint32_t injection_stale_boundary_count = 0;
static volatile uint32_t injection_header_read_count = 0;
static volatile uint32_t injection_header_crc_fail_count = 0;

static inline bool injection_header_crc_ok(const uint8_t *header)
{
    uint16_t embedded = (uint16_t)(((uint16_t)(header[2] & 0x01) << 10) |
                                    ((uint16_t)header[3] << 2) |
                                    ((header[4] >> 6) & 0x03));
    return calculate_flexray_header_crc(header) == embedded;
}

static int injection_channel_find(uint16_t target_id)
{
    for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        if (injection_channels[i].configured && injection_channels[i].target_id == target_id) {
            return i;
        }
    }
    return -1;
}

bool injection_channel_configure(uint16_t target_id, uint8_t source_mask, uint8_t direction,
                                  uint8_t cycle_mask, uint8_t cycle_base,
                                  bool gate_enabled, uint8_t gate_byte_offset,
                                  uint8_t gate_mask, uint8_t gate_expect)
{
    // gate_byte_offset indexes template_payload[MAX_FRAME_PAYLOAD_BYTES];
    // reject anything that could read out of bounds rather than trusting a
    // host-supplied offset. Only enforced when the gate is actually enabled.
    if (gate_enabled && gate_byte_offset >= MAX_FRAME_PAYLOAD_BYTES) {
        return false;
    }
    // This board has only the FR1/FR2 pair.
    if (direction != INJECT_DIRECTION_TO_FR1 && direction != INJECT_DIRECTION_TO_FR2) {
        return false;
    }

    int slot = injection_channel_find(target_id);
    if (slot < 0) {
        for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
            if (!injection_channels[i].configured) {
                slot = i;
                break;
            }
        }
    }
    if (slot < 0) {
        return false; // MAX_INJECTION_CHANNELS already in use by other target_ids
    }

    injection_channel_state_t *ch = &injection_channels[slot];
    ch->template_valid = false;
    ch->override_valid = false;
    ch->target_id = target_id;
    ch->source_mask = source_mask;
    ch->direction = direction;
    ch->cycle_mask = cycle_mask;
    ch->cycle_base = cycle_base;
    ch->gate_enabled = gate_enabled;
    ch->gate_byte_offset = gate_byte_offset;
    ch->gate_mask = gate_mask;
    ch->gate_expect = gate_expect;
    ch->configured = true;
    return true;
}

void injection_channel_unconfigure(uint16_t target_id)
{
    int slot = injection_channel_find(target_id);
    if (slot < 0) {
        return;
    }
    injection_channels[slot] = (injection_channel_state_t){0};
}

bool injection_channel_submit_payload(uint16_t target_id, const uint8_t *payload, uint16_t len)
{
    int slot = injection_channel_find(target_id);
    if (slot < 0 || payload == NULL || len > MAX_FRAME_PAYLOAD_BYTES) {
        return false;
    }
    injection_channel_state_t *ch = &injection_channels[slot];
    memcpy(ch->override_payload, payload, len);
    ch->override_len = len;
    ch->override_submit_time_us = time_us_32();
    ch->override_valid = true;
    return true;
}

void injection_channel_observe_frame(uint8_t source, uint16_t frame_id, uint8_t cycle_count,
                                      uint16_t frame_length, const uint8_t *captured_bytes)
{
    int slot = injection_channel_find(frame_id);
    if (slot < 0) {
        return;
    }
    injection_channel_state_t *ch = &injection_channels[slot];
    if ((source & ch->source_mask) == 0) {
        return;
    }
    if ((cycle_count & ch->cycle_mask) != ch->cycle_base) {
        return;
    }
    if (frame_length < (uint16_t)(5 + 2) || frame_length > (uint16_t)(5 + sizeof(ch->template_payload) + 3)) {
        return;
    }

    uint16_t payload_len = (uint16_t)(frame_length - 8);
    memcpy(ch->template_header, captured_bytes, 5);
    memcpy(ch->template_payload, captured_bytes + 5, payload_len);
    ch->template_payload_len = payload_len;
    ch->template_valid = true;
}

// Watches FR1's raw ring buffer for the next frame boundary and, as
// soon as a header is available, checks it against every configured
// channel's target_id.
void __time_critical_func(injection_poll_task)(void)
{
    static uint32_t last_boundary = 0;
    static bool boundary_inited = false;
    static bool reacted_this_frame = false;

    uint32_t boundary_now = streamer_fr1_prev_write_idx();
    if (!boundary_inited) {
        last_boundary = boundary_now;
        boundary_inited = true;
        return;
    }
    if (boundary_now != last_boundary) {
        last_boundary = boundary_now;
        reacted_this_frame = false;
        injection_boundary_count++;
    }
    if (reacted_this_frame) {
        return;
    }

    // injector_enabled is the same top-level kill switch injector_set_enabled()
    // exposes over the control channel (op 0x91) -- shared with the
    // adjacency-triggered mechanism above.
    bool any_configured = injector_enabled;
    if (any_configured) {
        any_configured = false;
        for (int i = 0; i < MAX_INJECTION_CHANNELS; i++) {
            if (injection_channels[i].configured) {
                any_configured = true;
                break;
            }
        }
    }
    if (!any_configured) {
        return; // nothing to do -- avoid the ring-read overhead entirely when unused/disabled
    }

    uint32_t idx_now = streamer_fr1_current_write_idx();
    uint32_t available = (idx_now - last_boundary) & FR1_RING_MASK;
    if (available > INJECT_MAX_PLAUSIBLE_GAP) {
        reacted_this_frame = true;
        injection_stale_boundary_count++;
        return;
    }
    if (available < 5) {
        return;
    }

    uint8_t header[5];
    streamer_fr1_read_bytes(last_boundary, header, 5);
    reacted_this_frame = true;
    injection_header_read_count++;

    if (!injection_header_crc_ok(header)) {
        injection_header_crc_fail_count++;
        return;
    }

    uint16_t frame_id = (uint16_t)(((uint16_t)(header[0] & 0x07) << 8) | header[1]);
    uint8_t cycle_count = header[4] & 0x3F;

    int slot = injection_channel_find(frame_id);
    if (slot < 0) {
        return;
    }
    injection_channel_state_t *ch = &injection_channels[slot];
    ch->id_match_count++;

    if ((cycle_count & ch->cycle_mask) != ch->cycle_base) {
        return;
    }
    ch->full_match_count++;

    if (!ch->template_valid) {
        ch->not_armed_count++;
        return;
    }
    if (!ch->override_valid) {
        ch->not_armed_count++;
        return;
    }
    if ((uint32_t)(time_us_32() - ch->override_submit_time_us) > INJECT_OVERRIDE_TIMEOUT_US) {
        ch->override_valid = false;
        ch->not_armed_count++;
        return;
    }
    if (ch->gate_enabled &&
        (ch->template_payload[ch->gate_byte_offset] & ch->gate_mask) != ch->gate_expect) {
        ch->not_armed_count++;
        return;
    }
    uint16_t payload_len = ch->template_payload_len;
    if (INJECT_SPLICE_OFFSET_BYTES >= payload_len) {
        // Misconfigured (splice offset doesn't fit this target's real
        // payload length) or the real frame is unexpectedly short.
        ch->not_armed_count++;
        return;
    }

    // Wait for the live relay to pass INJECT_SPLICE_OFFSET_BYTES payload
    // bytes before committing to inject
    uint32_t splice_target = (uint32_t)(5 + INJECT_SPLICE_OFFSET_BYTES - INJECT_TIMING_COMPENSATION_BYTES);
    uint32_t wait_start_us = time_us_32();
    for (;;) {
        idx_now = streamer_fr1_current_write_idx();
        available = (idx_now - last_boundary) & FR1_RING_MASK;
        if (available >= splice_target) {
            break;
        }
        if (available > INJECT_MAX_PLAUSIBLE_GAP) {
            injection_stale_boundary_count++;
            return;
        }
        if ((uint32_t)(time_us_32() - wait_start_us) > INJECT_SPLICE_WAIT_TIMEOUT_US) {
            return;
        }
    }

    // Build the full header+payload+CRC live
    uint8_t *buf = ch->build_buf;
    memcpy(buf, ch->template_header, 5);
    buf[4] = (uint8_t)((buf[4] & 0xC0) | (cycle_count & 0x3F));
    memcpy(buf + 5, ch->template_payload, payload_len);
    uint16_t override_copy_len = ch->override_len;
    if (override_copy_len > payload_len) {
        override_copy_len = payload_len;
    }
    if (override_copy_len > INJECT_SPLICE_OFFSET_BYTES) {
        memcpy(buf + 5 + INJECT_SPLICE_OFFSET_BYTES,
               ch->override_payload + INJECT_SPLICE_OFFSET_BYTES,
               (size_t)(override_copy_len - INJECT_SPLICE_OFFSET_BYTES));
    }
    fix_flexray_frame_crc(buf, (uint16_t)(5 + payload_len + 3));

    // Copy the spliced region into the aligned, DMA-safe staging buffer
    uint16_t splice_len = (uint16_t)(payload_len - INJECT_SPLICE_OFFSET_BYTES);
    uint16_t inject_len = (uint16_t)(splice_len + 3);
    memcpy(ch->inject_ready, buf + 5 + INJECT_SPLICE_OFFSET_BYTES, inject_len);

    inject_frame(ch->inject_ready, inject_len, ch->direction);

    // Publish what actually went out
    ch->fired_seq++;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ch->fired_len = (uint16_t)(5 + payload_len + 3);
    memcpy(ch->fired_frame, buf, ch->fired_len);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    ch->fired_seq++;

    ch->inject_fire_count++;
    ch->last_fire_time_us = time_us_32();
    ch->last_fire_time_valid = true;
}

void injection_channel_get_funnel(uint8_t idx, injection_channel_funnel_t *out)
{
    if (idx >= MAX_INJECTION_CHANNELS) {
        *out = (injection_channel_funnel_t){0};
        return;
    }
    injection_channel_state_t *ch = &injection_channels[idx];
    out->configured = ch->configured;
    out->target_id = ch->target_id;
    out->id_match = ch->id_match_count;
    out->full_match = ch->full_match_count;
    out->not_armed = ch->not_armed_count;
    out->inject_fire = ch->inject_fire_count;
    out->last_fire_time_valid = ch->last_fire_time_valid;
    out->last_fire_time_us = ch->last_fire_time_us;
}

bool injection_channel_take_fired(uint8_t idx, uint8_t *frame_out, uint16_t *len_out, uint32_t *last_seq)
{
    if (idx >= MAX_INJECTION_CHANNELS) {
        return false;
    }
    injection_channel_state_t *ch = &injection_channels[idx];
    uint32_t s1 = ch->fired_seq;
    if ((s1 & 1u) || s1 == *last_seq) {
        return false;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    uint16_t len = ch->fired_len;
    if (len > sizeof(ch->fired_frame)) {
        return false;
    }
    memcpy(frame_out, ch->fired_frame, len);
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (ch->fired_seq != s1) {
        return false;   // core1 overwrote it mid-copy; the next one will come through
    }
    *last_seq = s1;
    *len_out = len;
    return true;
}

void injection_get_shared_funnel(injection_shared_funnel_t *out)
{
    out->boundary = injection_boundary_count;
    out->stale_boundary = injection_stale_boundary_count;
    out->header_read = injection_header_read_count;
    out->header_crc_fail = injection_header_crc_fail_count;
}

void setup_forwarder_with_injector(PIO pio,
    uint rx_pin_from_fr1, uint tx_pin_to_fr2,
    uint rx_pin_from_fr2, uint tx_pin_to_fr1)
{
    pio_forwarder_with_injector = pio;
    uint offset = pio_add_program(pio, &flexray_forwarder_with_injector_program);
    sm_forwarder_with_injector_to_fr1 = pio_claim_unused_sm(pio, true);
    sm_forwarder_with_injector_to_fr2 = pio_claim_unused_sm(pio, true);

    flexray_forwarder_with_injector_program_init(pio, sm_forwarder_with_injector_to_fr2, offset, rx_pin_from_fr1, tx_pin_to_fr2);
    flexray_forwarder_with_injector_program_init(pio, sm_forwarder_with_injector_to_fr1, offset, rx_pin_from_fr2, tx_pin_to_fr1);
    setup_dma();
}
