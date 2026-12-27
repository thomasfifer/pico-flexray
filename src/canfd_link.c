#include "canfd_link.h"

#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/watchdog.h"
#include "hardware/gpio.h"
#include "board.h"
#include "fw_version.h"
#include "canfd_protocol.h"
#include "tcan4550.h"
#include "box_state.h"
#include "ota.h"
#include "flexray_frame.h"
#include "flexray_forwarder_with_injector.h"
#include "flexray_injection_channels.h"
#include "log_stream.h"
#include "inventory.h"

flexray_rx_stats_t g_flexray_rx_stats;

// ---------------------------------------------------------------------------
// Tunables (build-time)
// ---------------------------------------------------------------------------
// Boot default for FlexRay -> CAN-FD forwarding: 1 = forward everything,
// 0 = forward nothing until a SUBSCRIBE arrives. A runtime SUBSCRIBE always
// overrides this. (CMake option FORWARD_DEFAULT_ALL.)
#ifndef FORWARD_DEFAULT_ALL
#define FORWARD_DEFAULT_ALL 0
#endif
// Highest data rate SET_DATA_RATE may select (tcan_data_rate_t code).
#ifndef CANFD_MAX_DATA_RATE
#define CANFD_MAX_DATA_RATE 1   // TCAN_DATA_RATE_5M
#endif
// The heartbeat runs fast until the comma is heard, so a comma that is still
// fingerprinting (panda silent, nothing sent on this bus) sees several beats
// within its ~1 s window. Once the comma is on the bus it drops to 1 Hz.
#define HEARTBEAT_PERIOD_MS        1000
#define HEARTBEAT_FAST_PERIOD_MS   100
// Any frame from the comma within this window counts as "host alive": switches the
// controller from one-shot to normal (retransmitting) TX.
#define HOST_ALIVE_MS              1000
// Injection is disarmed if HOST_HEARTBEAT stops for this long.
#ifndef HOST_HEARTBEAT_TIMEOUT_MS
#define HOST_HEARTBEAT_TIMEOUT_MS  300
#endif
// After SET_DATA_RATE, the comma must be heard at the new rate within this window.
#define RATE_CONFIRM_MS            3000
#define MAX_SUBSCRIPTIONS          64
#define REPLY_QUEUE_LEN            16
#define STATUS_PAGE_MAX            4
// INVENTORY frames per GET_INVENTORY call (3 IDs each), so one call can't hog the link.
#define INVENTORY_FRAMES_PER_CMD   8
#define POST_ACTION_TIMEOUT_MS     200
// Log streaming switches itself off if the comma has been silent this long, so
// a forgotten dev setting can't keep loading the bus after the comma goes away.
#define LOG_STREAM_HOST_TIMEOUT_MS 5000
// Leave at least this many TX FIFO slots for forwarded FlexRay traffic.
#define LOG_STREAM_FIFO_RESERVE    4
#define LOG_STREAM_FRAMES_PER_LOOP 2

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
typedef struct {
    uint16_t id;
    uint8_t mask;
    uint8_t base;
    uint8_t stride;   // 0: a cycle pattern (mask/base); N: every Nth received occurrence (SUB_STRIDE_FLAG)
    uint8_t count;    // occurrences since the last one forwarded, for a stride
} subscription_t;

static uint8_t forward_mode;
static subscription_t subs[MAX_SUBSCRIPTIONS];
static uint8_t sub_count;

typedef struct {
    uint32_t id;
    bool fd;
    uint8_t len;
    uint8_t data[64];
} queued_frame_t;
static queued_frame_t reply_q[REPLY_QUEUE_LEN];
static uint8_t reply_head, reply_tail;

static absolute_time_t last_heartbeat;
static uint8_t hb_counter;

static bool host_ever_seen;
static absolute_time_t last_host_rx;         // any frame from the comma
static absolute_time_t last_host_heartbeat;  // HOST_HEARTBEAT specifically
static bool host_heartbeat_ever;

static bool rate_confirm_pending;
static absolute_time_t rate_confirm_deadline;
static bool forward_paused_until_host;


static uint32_t injected_seq_seen[MAX_INJECTION_CHANNELS];

typedef enum { POST_NONE, POST_SET_RATE, POST_REBOOT } post_action_t;
static post_action_t post_action;
static tcan_data_rate_t post_rate;
static absolute_time_t post_deadline;

static struct {
    uint32_t fwd_sent;
    uint32_t fwd_dropped_full;
    uint32_t fwd_injected;
    uint32_t rate_fallbacks;
    uint32_t cmd_count;
    uint32_t mirrored_rx;
    uint32_t reply_dropped;
} stats;

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------
static inline bool within_ms(absolute_time_t t, uint32_t ms)
{
    return absolute_time_diff_us(t, get_absolute_time()) < (int64_t)ms * 1000;
}

static bool host_alive(void)
{
    return host_ever_seen && within_ms(last_host_rx, HOST_ALIVE_MS);
}

static bool host_heartbeat_fresh(void)
{
    return host_heartbeat_ever && within_ms(last_host_heartbeat, HOST_HEARTBEAT_TIMEOUT_MS);
}

static void put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}

// CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected.
static uint8_t crc8_j1850(const uint8_t *d, uint8_t n)
{
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)(crc ^ 0xFF);
}

static void queue_reply(uint32_t id, bool fd, const uint8_t *data, uint8_t len)
{
    uint8_t next = (uint8_t)((reply_head + 1) % REPLY_QUEUE_LEN);
    if (next == reply_tail) {
        stats.reply_dropped++;
        return;
    }
    queued_frame_t *q = &reply_q[reply_head];
    q->id = id;
    q->fd = fd;
    q->len = len > 64 ? 64 : len;
    memcpy(q->data, data, q->len);
    reply_head = next;
}

static void drain_reply_queue(void)
{
    while (reply_tail != reply_head) {
        queued_frame_t *q = &reply_q[reply_tail];
        if (!tcan_send(true, q->id, true, q->fd, q->fd, q->data, q->len)) {
            return;   // priority buffer busy; retry next iteration
        }
        reply_tail = (uint8_t)((reply_tail + 1) % REPLY_QUEUE_LEN);
    }
}

static uint8_t reply_queue_free(void)
{
    return (uint8_t)(REPLY_QUEUE_LEN - 1 - ((reply_head - reply_tail + REPLY_QUEUE_LEN) % REPLY_QUEUE_LEN));
}

static bool reply_queue_idle(void)
{
    return reply_tail == reply_head && tcan_priority_buffer_free();
}

// ---------------------------------------------------------------------------
// Heartbeat
// ---------------------------------------------------------------------------
static void send_heartbeat(void)
{
    tcan_status_t ts;
    tcan_get_status(&ts);

    uint8_t flags = 0;
    if (box_is_mitm()) flags |= HB_FLAG_MITM;
    if (injector_is_enabled()) flags |= HB_FLAG_INJECTOR;
    if (box_fr_veh_active()) flags |= HB_FLAG_FR_VEH_ACTIVE;
    if (box_fr_ecu_active()) flags |= HB_FLAG_FR_ECU_ACTIVE;
    if (ota_buy_pending()) flags |= HB_FLAG_TBYB_PENDING;
    bypass_reason_t r = box_bypass_reason();
    if (!box_is_mitm() && r != BYPASS_REASON_BOOTING) flags |= HB_FLAG_BYPASS_LATCHED;
    if (forward_mode == SUB_MODE_ALL) flags |= HB_FLAG_FORWARD_ALL;
    if (host_alive()) flags |= HB_FLAG_HOST_ALIVE;

    uint8_t d[8];
    d[0] = CTRL_PROTO_VERSION;
    d[1] = FW_VERSION_MAJOR;
    d[2] = FW_VERSION_MINOR;
    d[3] = FW_VERSION_PATCH;
    d[4] = BOARD_HW_ID;
    d[5] = flags;
    d[6] = (uint8_t)((hb_counter & 0x0F) | ((uint8_t)ts.data_rate << 4));
    d[7] = crc8_j1850(d, 7);
    hb_counter++;
    // Classic CAN frame, so any panda bus configuration can read it.
    queue_reply(CANID_HEARTBEAT, false, d, 8);
}

// ---------------------------------------------------------------------------
// Forwarding
// ---------------------------------------------------------------------------
// Cycle patterns only: for the injected copies, which aren't occurrences of the received frame
static bool subscribed(uint16_t frame_id, uint8_t cycle)
{
    if (forward_mode == SUB_MODE_ALL) return true;
    if (forward_mode == SUB_MODE_NONE) return false;
    for (uint8_t i = 0; i < sub_count; i++) {
        if (subs[i].stride == 0 && subs[i].id == frame_id && (cycle & subs[i].mask) == subs[i].base) {
            return true;
        }
    }
    return false;
}

// A received frame: cycle patterns, and counts it for the stride entries. Called once per received frame.
static bool subscribed_occurrence(uint16_t frame_id, uint8_t cycle)
{
    if (forward_mode == SUB_MODE_ALL) return true;
    if (forward_mode == SUB_MODE_NONE) return false;
    bool hit = false;
    for (uint8_t i = 0; i < sub_count; i++) {
        subscription_t *s = &subs[i];
        if (s->id != frame_id) continue;
        if (s->stride == 0) {
            hit |= (cycle & s->mask) == s->base;
        } else if (++s->count >= s->stride) {
            s->count = 0;
            hit = true;
        }
    }
    return hit;
}

static void forward(uint8_t src_code, uint16_t frame_id, uint8_t cycle, const uint8_t *payload, uint16_t len)
{
    if (len <= 64) {
        if (!tcan_send(false, FWD_CANID(FWD_TAG_SINGLE, src_code, frame_id, cycle), true, true, true,
                       payload, (uint8_t)len)) {
            stats.fwd_dropped_full++;
            return;
        }
        stats.fwd_sent++;
        return;
    }
    // Segmented: byte 0 = seg_index<<4 | seg_count, then up to 63 payload bytes.
    uint8_t seg_count = (uint8_t)((len + 62) / 63);
    if (tcan_tx_fifo_free() < seg_count) {
        stats.fwd_dropped_full++;   // all or nothing, so the comma never sees a partial frame
        return;
    }
    uint8_t buf[64];
    for (uint8_t i = 0; i < seg_count; i++) {
        uint16_t off = (uint16_t)(i * 63u);
        uint16_t n = (uint16_t)(len - off > 63 ? 63 : len - off);
        buf[0] = (uint8_t)((i << 4) | seg_count);
        memcpy(buf + 1, payload + off, n);
        if (!tcan_send(false, FWD_CANID(FWD_TAG_SEGMENTED, src_code, frame_id, cycle), true, true, true,
                       buf, (uint8_t)(n + 1))) {
            stats.fwd_dropped_full++;
            return;
        }
    }
    stats.fwd_sent++;
}

static bool forwarding_allowed(void)
{
    return tcan_ready() && !ota_session_active() && !forward_paused_until_host && forward_mode != SUB_MODE_NONE;
}

void canfd_link_forward_frame(uint8_t raw_source, uint16_t frame_id, uint8_t cycle_count,
                              const uint8_t *payload, uint8_t payload_len)
{
    box_note_fr_activity((raw_source & FROM_FR2) != 0, (raw_source & FROM_FR1) != 0);

    if (!forwarding_allowed() || !subscribed_occurrence(frame_id, cycle_count)) {
        return;
    }
    uint8_t src;
    if (!box_is_mitm()) {
        src = FWD_SRC_BYPASS;
    } else if (raw_source & FROM_FR1) {
        src = FWD_SRC_ECU;
    } else {
        src = FWD_SRC_VEHICLE;
    }
    forward(src, frame_id, cycle_count, payload, payload_len);
}

static void forward_injected_frames(void)
{
    for (uint8_t i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        uint8_t frame[5 + MAX_FRAME_PAYLOAD_BYTES + 3];
        uint16_t len;
        if (!injection_channel_take_fired(i, frame, &len, &injected_seq_seen[i])) {
            continue;
        }
        if (!forwarding_allowed() || len < 8) {
            continue;
        }
        uint16_t fid = (uint16_t)(((frame[0] & 0x07) << 8) | frame[1]);
        uint8_t cycle = frame[4] & 0x3F;
        if (!subscribed(fid, cycle)) {
            continue;
        }
        forward(FWD_SRC_INJECTED, fid, cycle, frame + 5, (uint16_t)(len - 8));
        stats.fwd_injected++;
    }
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
static uint8_t ack(uint8_t *reply, const uint8_t *cmd_frame, uint8_t status)
{
    reply[0] = cmd_frame[1];
    reply[1] = cmd_frame[2];
    reply[2] = status;
    return 3;
}

static void put_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}

static void build_status_page(uint8_t page, uint8_t *d)
{
    memset(d, 0, 64);
    d[0] = page;
    tcan_status_t ts;
    tcan_get_status(&ts);
    if (page == 0) {
        d[1] = CTRL_PROTO_VERSION;
        d[2] = FW_VERSION_MAJOR;
        d[3] = FW_VERSION_MINOR;
        d[4] = FW_VERSION_PATCH;
        d[5] = BOARD_HW_ID;
        put_u32(d + 6, FW_GIT_HASH);
        put_u32(d + 10, box_reset_reason_raw());
        d[14] = box_is_mitm() ? 1 : 0;
        d[15] = (uint8_t)box_bypass_reason();
        d[16] = (uint8_t)box_last_self_check();
        d[17] = (uint8_t)(int8_t)ota_boot_partition();
        d[18] = (uint8_t)((ota_buy_pending() ? 1 : 0) | (ota_last_update_reverted() ? 2 : 0) |
                          (ota_session_active() ? 4 : 0) | (box_errn_fr1_ok() ? 8 : 0) |
                          (box_errn_fr2_ok() ? 16 : 0) | (tcan_ready() ? 32 : 0) |
                          (injector_is_enabled() ? 64 : 0) | (host_alive() ? 128 : 0));
        d[19] = (uint8_t)ts.data_rate;
        d[20] = forward_mode;
        d[21] = sub_count;
        d[22] = ts.tec;
        d[23] = ts.rec;
        d[24] = (uint8_t)((ts.error_passive ? 1 : 0) | (ts.bus_off ? 2 : 0) | (ts.auto_retransmit ? 4 : 0) |
                          (forward_paused_until_host ? 8 : 0));
        d[25] = (uint8_t)((ts.last_error_code & 0x7) | ((ts.last_data_error_code & 0x7) << 4));
        put_u32(d + 26, to_ms_since_boot(get_absolute_time()) / 1000);
        put_u32(d + 30, ts.bus_off_count);
        put_u32(d + 34, ts.spi_error_count);
        put_u32(d + 38, stats.fwd_sent);
        put_u32(d + 42, stats.fwd_dropped_full);
        put_u32(d + 46, ts.rx_lost_count);
        put_u32(d + 50, stats.rate_fallbacks);
        put_u32(d + 54, stats.cmd_count);
        put_u32(d + 58, ts.rx_count);
        d[62] = log_stream_level();
    } else if (page == 1) {
        put_u32(d + 4, g_flexray_rx_stats.valid_frames);
        put_u32(d + 8, g_flexray_rx_stats.parse_fail);
        put_u32(d + 12, stats.mirrored_rx);
        put_u32(d + 16, g_flexray_rx_stats.null_frames);
        put_u32(d + 20, stats.fwd_injected);
        // 4 channels x 10 bytes: [u16 target_id][u8 configured][u8 stale (saturating)][u32 inject_fire]
        // [u16 not_armed (low 16 bits)]
        for (uint8_t i = 0; i < MAX_INJECTION_CHANNELS && i < 4; i++) {
            injection_channel_funnel_t f;
            injection_channel_get_funnel(i, &f);
            uint8_t *c = d + 24 + i * 10;
            c[0] = (uint8_t)f.target_id;
            c[1] = (uint8_t)(f.target_id >> 8);
            c[2] = f.configured ? 1 : 0;
            c[3] = f.stale > 255u ? 255u : (uint8_t)f.stale;
            put_u32(c + 4, f.inject_fire);
            c[8] = (uint8_t)f.not_armed;
            c[9] = (uint8_t)(f.not_armed >> 8);
        }
    } else if (page == 2 || page == 3) {
        // Page 2: channels 0-1, page 3: channels 2-3, in full, 28 bytes each from byte 4:
        // [u16 target_id][u16 trigger_id][u32 trigger][u32 full_match][u32 not_armed][u32 stale]
        // [u32 aborted][u32 inject_fire]
        for (uint8_t k = 0; k < 2; k++) {
            uint8_t i = (uint8_t)((page - 2) * 2 + k);
            if (i >= MAX_INJECTION_CHANNELS) break;
            injection_channel_funnel_t f;
            injection_channel_get_funnel(i, &f);
            uint8_t *c = d + 4 + k * 28;
            put_u16(c, f.target_id);
            put_u16(c + 2, f.trigger_id);
            put_u32(c + 4, f.trigger);
            put_u32(c + 8, f.full_match);
            put_u32(c + 12, f.not_armed);
            put_u32(c + 16, f.stale);
            put_u32(c + 20, f.aborted);
            put_u32(c + 24, f.inject_fire);
        }
    } else if (page == 4) {
        // Channel table, 15 bytes per channel 0-3 from byte 4: [u16 payload_id][u16 target_id]
        // [u8 cycle_mask][u8 cycle_base][u8 flags][u32 payload_rx][u16 payload_overwritten]
        // [u16 payload_rejected]. flags: b0 configured, b1 source FR1 (else FR2),
        // b2 direction toward FR2 (else FR1), b3 gate enabled. 16-bit counters are the low bits.
        for (uint8_t i = 0; i < MAX_INJECTION_CHANNELS && i < 4; i++) {
            injection_channel_funnel_t f;
            injection_channel_get_funnel(i, &f);
            uint8_t *c = d + 4 + i * 15;
            put_u16(c, f.payload_id);
            put_u16(c + 2, f.target_id);
            c[4] = f.cycle_mask;
            c[5] = f.cycle_base;
            c[6] = (uint8_t)((f.configured ? 1 : 0) | (f.source_mask == FROM_FR1 ? 2 : 0) |
                             (f.direction == INJECT_DIRECTION_TO_FR2 ? 4 : 0) | (f.gate_enabled ? 8 : 0));
            put_u32(c + 7, f.payload_rx);
            put_u16(c + 11, (uint16_t)f.payload_overwritten);
            put_u16(c + 13, (uint16_t)f.payload_rejected);
        }
    }
}

// [schema_ver][field_len][fields], same as the USB op 0x92. 14 bytes:
//   u16 target_id, u16 trigger_id, u8 source_mask, u8 direction, u8 cycle_mask, u8 cycle_base,
//   u8 gate_enabled, u8 gate_byte_offset, u8 gate_mask, u8 gate_expect, u16 payload_id (0 = target_id)
// Reply (status OK or BAD_ARG/NO_SPACE from the channel table): [channel index or 0xFF][CFG_RESULT_*]
static uint8_t cmd_channel_configure(const uint8_t *a, uint8_t n, uint8_t *reply_extra)
{
    reply_extra[0] = 0xFF;
    reply_extra[1] = INJ_CFG_BAD_ARG;
    if (n < 2 || (uint8_t)(n - 2) < a[1]) return ST_BAD_LENGTH;
    uint8_t major = a[0] >> 4;
    if (major != 2 && major != 3) return ST_BAD_VERSION;
    if (a[1] < (major == 3 ? 14 : 12)) return ST_BAD_LENGTH;
    const uint8_t *f = a + 2;
    uint16_t target_id = (uint16_t)(f[0] | (f[1] << 8));
    uint16_t trigger_id = (uint16_t)(f[2] | (f[3] << 8));
    uint16_t payload_id = major == 3 ? (uint16_t)(f[12] | (f[13] << 8)) : target_id;
    if (payload_id == 0) payload_id = target_id;
    uint8_t slot = 0xFF;
    injection_cfg_result_t r = injection_channel_configure(payload_id, target_id, trigger_id, f[4], f[5], f[6], f[7],
                                                           f[8] != 0, f[9], f[10], f[11], &slot);
    reply_extra[0] = r == INJ_CFG_OK ? slot : 0xFF;
    reply_extra[1] = (uint8_t)r;
    switch (r) {
    case INJ_CFG_OK:
        printf("Channel %u config: target_id=0x%03X trigger_id=0x%03X payload_id=0x%03X cycles &0x%02X==%u schema=v%u.%u\n",
               slot, target_id, trigger_id, payload_id, f[6] & 0x3F, f[7], major, a[0] & 0xF);
        return ST_OK;
    case INJ_CFG_NO_SPACE:
        return ST_NO_SPACE;
    default:
        printf("Channel config rejected (%u): target_id=0x%03X payload_id=0x%03X\n", (unsigned)r, target_id,
               payload_id);
        return ST_BAD_ARG;
    }
}


// Queues up to INVENTORY_FRAMES_PER_CMD INVENTORY frames; the ACK (queued by the
// caller after these) carries where to continue.
static uint8_t cmd_get_inventory(const uint8_t *a, uint8_t n, uint8_t *reply_extra)
{
    if (n < 3) return ST_BAD_LENGTH;
    uint8_t source = a[0];
    if (!inventory_source_valid(source)) return ST_BAD_ARG;
    uint16_t next_id = (uint16_t)(a[1] | (a[2] << 8));
    if (next_id > 2047) return ST_BAD_ARG;
    if (reply_queue_free() < INVENTORY_FRAMES_PER_CMD + 1) return ST_BUSY;   // + the ACK
    if (next_id == 0) next_id = 1;
    for (uint8_t i = 0; i < INVENTORY_FRAMES_PER_CMD; i++) {
        uint8_t d[64];
        inventory_build_frame(source, &next_id, d);
        queue_reply(CANID_INVENTORY, true, d, 64);
        if (next_id == 0) break;
    }
    put_u16(reply_extra, next_id);
    put_u16(reply_extra + 2, inventory_count(source));
    return ST_OK;
}

static uint8_t cmd_subscribe(const uint8_t *a, uint8_t n)
{
    if (n < 2) return ST_BAD_LENGTH;
    uint8_t mode = a[0];
    uint8_t count = a[1];
    if ((uint16_t)(n - 2) < (uint16_t)count * 4) return ST_BAD_LENGTH;
    switch (mode) {
    case SUB_MODE_NONE:
    case SUB_MODE_ALL:
        forward_mode = mode;
        sub_count = 0;
        return ST_OK;
    case SUB_MODE_LIST_REPLACE:
        sub_count = 0;
        /* fall through */
    case SUB_MODE_LIST_APPEND:
        if ((uint16_t)sub_count + count > MAX_SUBSCRIPTIONS) return ST_NO_SPACE;
        for (uint8_t i = 0; i < count; i++) {
            const uint8_t *e = a + 2 + i * 4;
            if ((e[2] & SUB_STRIDE_FLAG) && e[3] == 0) return ST_BAD_ARG;
        }
        for (uint8_t i = 0; i < count; i++) {
            const uint8_t *e = a + 2 + i * 4;
            subscription_t *s = &subs[sub_count];
            s->id = (uint16_t)(e[0] | (e[1] << 8));
            s->stride = (e[2] & SUB_STRIDE_FLAG) ? e[3] : 0;
            s->mask = s->stride ? 0 : (e[2] & 0x3F);
            s->base = s->stride ? 0 : (e[3] & 0x3F);
            s->count = s->stride ? (uint8_t)(sub_count % s->stride) : 0;  // staggered, so strides don't all fire at once
            sub_count++;
        }
        forward_mode = SUB_MODE_LIST_REPLACE;   // "list" mode
        return ST_OK;
    default:
        return ST_BAD_ARG;
    }
}

uint8_t canfd_link_dispatch_cmd(const uint8_t *frame, uint8_t len, uint8_t *reply)
{
    if (len < 4) {
        return 0;   // can't even address an ack
    }
    stats.cmd_count++;
    if ((frame[0] >> 4) != CTRL_PROTO_MAJOR) {
        return ack(reply, frame, ST_BAD_VERSION);
    }
    uint8_t arg_len = frame[3];
    if ((uint8_t)(len - 4) < arg_len) {
        return ack(reply, frame, ST_BAD_LENGTH);
    }
    const uint8_t *a = frame + 4;
    uint8_t n;

    LOG_VERBOSE("CMD 0x%02x seq %u args %u\n", frame[1], frame[2], arg_len);

    switch (frame[1]) {
    case CMD_GET_STATUS: {
        uint8_t page = arg_len >= 1 ? a[0] : 0;
        if (page > STATUS_PAGE_MAX) return ack(reply, frame, ST_BAD_ARG);
        uint8_t d[64];
        build_status_page(page, d);
        queue_reply(CANID_STATUS, true, d, 64);
        return ack(reply, frame, ST_OK);
    }
    case CMD_INJECTOR_ENABLE:
        if (arg_len < 1) return ack(reply, frame, ST_BAD_LENGTH);
        if (a[0]) {
            if (!box_is_mitm() || !host_heartbeat_fresh()) {
                return ack(reply, frame, ST_REFUSED);
            }
            injector_set_enabled(true);
        } else {
            injector_set_enabled(false);
        }
        return ack(reply, frame, ST_OK);

    case CMD_CHANNEL_CONFIGURE: {
        uint8_t extra[2];
        uint8_t st = cmd_channel_configure(a, arg_len, extra);
        n = ack(reply, frame, st);
        if (st == ST_OK || st == ST_BAD_ARG || st == ST_NO_SPACE) {
            reply[n++] = extra[0];
            reply[n++] = extra[1];
        }
        return n;
    }

    case CMD_CHANNEL_UNCONFIGURE:
        // [u16 id]: the channel with payload_id == id, else every channel with target_id == id.
        // reply[0] = channels removed.
        if (arg_len < 2) return ack(reply, frame, ST_BAD_LENGTH);
        {
            uint8_t removed = injection_channel_unconfigure((uint16_t)(a[0] | (a[1] << 8)));
            n = ack(reply, frame, ST_OK);
            reply[n++] = removed;
            return n;
        }

    case CMD_SUBSCRIBE:
        return ack(reply, frame, cmd_subscribe(a, arg_len));

    case CMD_ENTER_MITM: {
        if (ota_buy_pending() || ota_session_active()) {
            return ack(reply, frame, ST_BUSY);
        }
        uint32_t check = box_enter_mitm();
        if (check == 0) inventory_clear();   // fresh per-side inventory for the new relay state
        n = ack(reply, frame, check == 0 ? ST_OK : ST_REFUSED);
        reply[n++] = (uint8_t)check;
        return n;
    }
    case CMD_ENTER_BYPASS:
        box_enter_bypass(BYPASS_REASON_COMMANDED);
        inventory_clear();
        return ack(reply, frame, ST_OK);

    case CMD_SET_DATA_RATE:
        if (arg_len < 1) return ack(reply, frame, ST_BAD_LENGTH);
        if (a[0] > CANFD_MAX_DATA_RATE || a[0] >= TCAN_DATA_RATE_COUNT) return ack(reply, frame, ST_BAD_ARG);
        // Ack at the current rate, then switch once the ack is on the wire.
        post_action = POST_SET_RATE;
        post_rate = (tcan_data_rate_t)a[0];
        post_deadline = make_timeout_time_ms(POST_ACTION_TIMEOUT_MS);
        return ack(reply, frame, ST_OK);

    case CMD_REBOOT:
        if (arg_len < 1 || a[0] != 0x5A) return ack(reply, frame, ST_BAD_ARG);
        post_action = POST_REBOOT;
        post_deadline = make_timeout_time_ms(POST_ACTION_TIMEOUT_MS);
        return ack(reply, frame, ST_OK);

    case CMD_SET_LOG:
        if (arg_len < 1) return ack(reply, frame, ST_BAD_LENGTH);
        if (a[0] > LOG_LEVEL_MAX) return ack(reply, frame, ST_BAD_ARG);
        log_stream_set_level(a[0]);
        printf("Log stream level %u\n", a[0]);
        n = ack(reply, frame, ST_OK);
        reply[n++] = log_stream_level();
        return n;

    case CMD_GET_INVENTORY: {
        uint8_t extra[4];
        uint8_t st = cmd_get_inventory(a, arg_len, extra);
        n = ack(reply, frame, st);
        if (st == ST_OK) {
            memcpy(reply + n, extra, sizeof(extra));
            n = (uint8_t)(n + sizeof(extra));
        }
        return n;
    }

    default:
        return ack(reply, frame, ST_UNKNOWN_CMD);
    }
}

// ---------------------------------------------------------------------------
// RX
// ---------------------------------------------------------------------------
void canfd_link_touch_host_heartbeat(void)
{
    last_host_heartbeat = get_absolute_time();
    host_heartbeat_ever = true;
}

bool canfd_link_host_seen_since_boot(void)
{
    return host_ever_seen;
}

static void handle_rx(const tcan_frame_t *f)
{
    last_host_rx = get_absolute_time();
    host_ever_seen = true;
    forward_paused_until_host = false;
    if (f->fd && f->brs) {
        // Only a frame that used the data phase proves the new data rate works.
        rate_confirm_pending = false;
    }

    uint8_t reply[64];
    uint8_t n;

    if (!f->extended) {
        // Injection payload on a channel's payload_id (target_id by default). A no-op unless a
        // channel has that payload_id.
        if (injection_channel_submit_payload((uint16_t)f->id, f->data, f->len)) {
            stats.mirrored_rx++;
        }
        return;
    }
    switch (f->id) {
    case CANID_HOST_HEARTBEAT:
        canfd_link_touch_host_heartbeat();
        break;
    case CANID_CMD:
        n = canfd_link_dispatch_cmd(f->data, f->len, reply);
        if (n) queue_reply(CANID_CMD_ACK, true, reply, n);
        break;
    case CANID_OTA_CTRL:
        n = ota_handle_ctrl(f->data, f->len, reply);
        if (n) queue_reply(CANID_OTA_ACK, true, reply, n);
        break;
    case CANID_OTA_DATA:
        n = ota_handle_data(f->data, f->len, reply);
        if (n) queue_reply(CANID_OTA_ACK, true, reply, n);
        break;
    default:
        break;
    }
}

// ---------------------------------------------------------------------------
// Task
// ---------------------------------------------------------------------------
bool canfd_link_init(void)
{
    forward_mode = FORWARD_DEFAULT_ALL ? SUB_MODE_ALL : SUB_MODE_NONE;
    last_heartbeat = nil_time;  // first heartbeat as soon as the period has elapsed since boot
    return tcan_init();
}

static void run_post_action(void)
{
    if (post_action == POST_NONE) return;
    if (!reply_queue_idle() && !time_reached(post_deadline)) return;

    if (post_action == POST_SET_RATE) {
        tcan_status_t ts;
        tcan_get_status(&ts);
        if (post_rate != ts.data_rate) {
            tcan_set_data_rate(post_rate);
            printf("CAN-FD data rate -> code %u\n", post_rate);
            if (post_rate != TCAN_DATA_RATE_2M) {
                rate_confirm_pending = true;
                rate_confirm_deadline = make_timeout_time_ms(RATE_CONFIRM_MS);
            }
        }
    } else if (post_action == POST_REBOOT) {
        watchdog_reboot(0, 0, 0);
    }
    post_action = POST_NONE;
}

static void stream_log(void)
{
    if (log_stream_level() == LOG_LEVEL_OFF) {
        return;
    }
    if (!host_ever_seen || !within_ms(last_host_rx, LOG_STREAM_HOST_TIMEOUT_MS)) {
        log_stream_set_level(LOG_LEVEL_OFF);
        printf("Log stream off: comma went quiet\n");
        return;
    }
    if (ota_session_active()) {
        return;
    }
    // Nothing printed while sending log frames may be captured into the log
    // ring, or the stream could feed itself (see log_stream_suppress_capture).
    log_stream_suppress_capture(true);
    for (int i = 0; i < LOG_STREAM_FRAMES_PER_LOOP; i++) {
        if (tcan_tx_fifo_free() <= LOG_STREAM_FIFO_RESERVE) {
            break;
        }
        uint8_t d[64];
        uint8_t n = log_stream_next_frame(d);
        if (n == 0 || !tcan_send(false, CANID_LOG, true, true, true, d, n)) {
            break;
        }
    }
    log_stream_suppress_capture(false);
}

static void fall_back_to_2m(const char *why)
{
    tcan_status_t ts;
    tcan_get_status(&ts);
    if (ts.data_rate != TCAN_DATA_RATE_2M) {
        tcan_set_data_rate(TCAN_DATA_RATE_2M);
        stats.rate_fallbacks++;
        printf("CAN-FD data rate fallback to 2M (%s)\n", why);
    }
    rate_confirm_pending = false;
}

void canfd_link_task(void)
{
    uint8_t reply[64];

    // TBYB confirmation must not depend on the CAN link: on a factory flash the
    // box is on USB power only and the TCAN4550 (VSUP from 12 V) is unpowered.
    // After a CAN OTA, ota_task additionally requires contact from the comma.
    uint8_t n = ota_task(core1_alive_counter != 0, host_ever_seen, reply);

    // Host liveness gates injection -- checked even if the CAN link is down, since
    // the injector can also be enabled over the USB bench path.
    if (injector_is_enabled() && !host_heartbeat_fresh()) {
        injector_set_enabled(false);
        printf("Injector disarmed: host heartbeat lost\n");
    }

    if (!tcan_ready()) {
        return;
    }
    if (n) queue_reply(CANID_OTA_ACK, true, reply, n);

    tcan_frame_t f;
    for (int i = 0; i < 8 && tcan_receive(&f); i++) {
        handle_rx(&f);
    }

    // Status/interrupt housekeeping costs several SPI reads: do it every 2 ms, or
    // immediately when nINT is asserted.
    static absolute_time_t next_service;
    bool bus_off = false;
    if (!gpio_get(TCAN_NINT_PIN) || time_reached(next_service)) {
        next_service = make_timeout_time_ms(2);
        bus_off = tcan_service();
    }
    if (bus_off) {
        // Bus-off: most likely a data-rate mismatch with the panda. Drop back to
        // the default rate and stop forwarding until the comma is heard again;
        // the heartbeat keeps going so the comma can re-detect us.
        fall_back_to_2m("bus-off");
        forward_paused_until_host = true;
    }
    if (rate_confirm_pending && time_reached(rate_confirm_deadline)) {
        fall_back_to_2m("no frames from comma at new rate");
    }

    tcan_status_t ts;
    tcan_get_status(&ts);
    bool alive = host_alive();

    // A comma that reboots comes back at panda's default 2M and in listen-only
    // mode, so a stale 5M setting would never produce a bus-off -- forwarded BRS
    // frames would just be lost. Return to the default whenever the comma goes
    // quiet; it re-negotiates when it sees the heartbeat's rate code.
    if (ts.data_rate != TCAN_DATA_RATE_2M && !rate_confirm_pending && !alive) {
        fall_back_to_2m("comma went quiet");
        tcan_get_status(&ts);
    }

    // One-shot TX while nobody may be ACKing (panda silent / bus-monitoring);
    // normal retransmitting TX once the comma is actively on the bus.
    if (alive != ts.auto_retransmit) {
        tcan_set_auto_retransmit(alive);
        LOG_VERBOSE("CAN-FD TX mode: %s\n", alive ? "retransmit" : "one-shot");
    }

    // The period is chosen per pass, so the box speeds up as soon as the comma
    // goes quiet (e.g. it rebooted) instead of waiting out a 1 s slot.
    if (!within_ms(last_heartbeat, alive ? HEARTBEAT_PERIOD_MS : HEARTBEAT_FAST_PERIOD_MS)) {
        last_heartbeat = get_absolute_time();
        send_heartbeat();
    }

    forward_injected_frames();
    drain_reply_queue();
    stream_log();
    run_post_action();

    if (ota_reboot_requested() && reply_queue_idle()) {
        sleep_ms(5);
        ota_do_reboot();
    }
}
