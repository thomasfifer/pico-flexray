#ifndef FLEXRAY_FORWARDER_WITH_INJECTOR_H
#define FLEXRAY_FORWARDER_WITH_INJECTOR_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "flexray_injection_channels.h"

// Cache a frame's raw bytes (header+payload+CRC) when rules match
void try_cache_last_target_frame(uint16_t frame_id, uint8_t cycle_count, uint16_t frame_length, uint8_t *captured_bytes);

// On receiving a frame, check triggers; if matched, mutate template and request injection
void try_inject_frame(uint16_t frame_id, uint8_t cycle_count);

void setup_forwarder_with_injector(PIO pio,
    uint rx_pin_from_fr1, uint tx_pin_to_fr2,
    uint rx_pin_from_fr2, uint tx_pin_to_fr1);

// Submit a host-provided replacement slice to be used on next matching injection
// bytes must contain only the replacement payload slice; length must equal rule->replace_len
// The override applies when id matches a rule's target_id and (cycle_count & rule->cycle_mask) == rule->cycle_base
bool injector_submit_override(uint16_t id, uint8_t base, uint16_t len, const uint8_t *bytes);

// Enable/disable injection at runtime
void injector_set_enabled(bool enabled);
bool injector_is_enabled(void);

// ===========================================================================
// Generic, live-header-triggered injection channels.
//
// Unlike the adjacency-triggered INJECT_TRIGGERS[] mechanism above (which
// arms from a separate, earlier "trigger" frame), these channels watch the
// *target* frame's own header live and decide in real time.
//
// Every field of a channel (target_id, cycle_mask/base, gate condition) is
// runtime-configured.
// ===========================================================================

// Configure (or reconfigure) a channel by target_id, allocating a free slot
// if this target_id isn't already configured. Returns false if no free slot
// is available (MAX_INJECTION_CHANNELS reached) or fewer than
// MAX_INJECTION_CHANNELS are in use, false otherwise.
//
// gate_enabled selects whether template_payload[gate_byte_offset] & gate_mask
// must equal gate_expect (checked against the most recent genuine
// observation) before this channel will ever inject. Reconfiguring an existing
// target_id resets its cached template and any pending payload override (both
// are specific to the previous config and shouldn't carry over).
bool injection_channel_configure(uint16_t target_id, uint8_t source_mask, uint8_t direction,
                                  uint8_t cycle_mask, uint8_t cycle_base,
                                  bool gate_enabled, uint8_t gate_byte_offset,
                                  uint8_t gate_mask, uint8_t gate_expect);

// Remove a channel's configuration entirely (frees its slot). The channel
// stops matching any traffic and any pending override is discarded.
void injection_channel_unconfigure(uint16_t target_id);

// Submit the full desired payload for a channel's target frame, consumed once by the
// next genuinely-matching frame instance, then discarded. Only bytes at and
// after INJECT_SPLICE_OFFSET_BYTES are ever actually used; earlier bytes are
// always genuinely relayed from the live bus regardless of what's submitted
// here. Returns false if target_id isn't configured or len is out of range.
bool injection_channel_submit_payload(uint16_t target_id, const uint8_t *payload, uint16_t len);

// Called for every valid parsed frame (same call site as
// try_cache_last_target_frame) so channels can cache genuine header/payload
// context (needed for correct CRC computation and the gate check) from
// real, matching traffic.
void injection_channel_observe_frame(uint8_t source, uint16_t frame_id, uint8_t cycle_count,
                                      uint16_t frame_length, const uint8_t *captured_bytes);

// Call continuously (tight loop, no sleep) from core1, alongside servicing
// PIO interrupts -- see main.c's core1_entry. Watches FR1's raw ring buffer
// for the next frame boundary and reacts within that same frame if it
// matches a configured channel's target_id/cycle.
void injection_poll_task(void);

// Per-channel diagnostic funnel counters -- see the equivalent counters'
// comment in flexray_fowarder_with_injector.c for what each stage means and
// how to use the rates to localize a failure. idx must be < MAX_INJECTION_CHANNELS.
typedef struct {
    bool configured;
    uint16_t target_id;
    uint32_t id_match;
    uint32_t full_match;
    uint32_t not_armed;
    uint32_t inject_fire;
    bool last_fire_time_valid;
    uint32_t last_fire_time_us;
} injection_channel_funnel_t;

typedef struct {
    uint32_t boundary;
    uint32_t stale_boundary;
    uint32_t header_read;
    uint32_t header_crc_fail;
} injection_shared_funnel_t;

void injection_channel_get_funnel(uint8_t idx, injection_channel_funnel_t *out);

// Core0: fetch the most recent frame (header + payload + CRC) channel idx actually
// injected, if it is newer than *last_seq (updated on success). Used to forward
// injected frames to the comma so logs show what the car really received.
bool injection_channel_take_fired(uint8_t idx, uint8_t *frame_out, uint16_t *len_out, uint32_t *last_seq);
void injection_get_shared_funnel(injection_shared_funnel_t *out);

#endif // FLEXRAY_FORWARDER_WITH_INJECTOR_H


