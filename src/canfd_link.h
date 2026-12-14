#ifndef CANFD_LINK_H
#define CANFD_LINK_H

#include <stdint.h>
#include <stdbool.h>

// Comma <-> harness box link over CAN-FD (TCAN4550, panda bus 1):
// heartbeat, control commands, forwarding of FlexRay traffic, mirrored-ID
// injection payloads, data-rate negotiation and OTA transport.
// See docs/canfd_protocol.md. Core0 only.

// Counters filled in by main.c's FlexRay receive loop, reported in STATUS page 1.
typedef struct {
    uint32_t valid_frames;
    uint32_t parse_fail;
    uint32_t null_frames;
} flexray_rx_stats_t;
extern flexray_rx_stats_t g_flexray_rx_stats;

// Brings up the TCAN4550. Returns its self-test result.
bool canfd_link_init(void);

// Call every main-loop iteration: RX, heartbeat, reply queue, rate/DAR
// management, OTA timeouts, injected-frame forwarding, host-liveness checks.
void canfd_link_task(void);

// Forward one received, valid, non-null FlexRay frame (if subscribed).
// raw_source is FROM_FR1 / FROM_FR2 (which receiver saw it).
void canfd_link_forward_frame(uint8_t raw_source, uint16_t frame_id, uint8_t cycle_count,
                              const uint8_t *payload, uint8_t payload_len);

// Run one CMD frame ([proto_ver][cmd][seq][arg_len][args...]) and build its
// CMD_ACK payload. Also used by the USB bench path. Returns the reply length.
uint8_t canfd_link_dispatch_cmd(const uint8_t *frame, uint8_t len, uint8_t *reply);

// Host (comma) liveness: called for every HOST_HEARTBEAT received, and by the USB
// bench path for panda.py's heartbeat request.
void canfd_link_touch_host_heartbeat(void);

bool canfd_link_host_seen_since_boot(void);

#endif // CANFD_LINK_H
