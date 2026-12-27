// Host tests for multi-phase injection channels and the CAN-FD command layer on top of
// them. Builds the real firmware sources against tests/stubs; run tests/run_tests.sh.
//
// Bus model: frame 32 (target) follows frame 31 (trigger) in every cycle, from the
// vehicle side (FR2), injected toward the ECU (FR1). 5 ms per cycle. Frame 32 is
// multiplexed: phase A in cycle % 8 == 2 (mask 0x07 base 2), phase B in cycle % 4 == 1
// (mask 0x03 base 1).

#include <stdio.h>
#include <string.h>

#include "../src/flexray_fowarder_with_injector.c"
#include "../src/canfd_link.c"
#include "../src/rx_parse.h"

typedef struct {
    uint sm;
    uint32_t len;
    uint8_t bytes[264];
} stub_injection_t;
extern stub_injection_t stub_injections[];
extern int stub_injection_count;
extern uint stub_tx_fifo_level;

static int failures, checks;
#define CHECK(cond) do { checks++; if (!(cond)) { failures++; \
    printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { checks++; long _a = (long)(a), _b = (long)(b); if (_a != _b) { failures++; \
    printf("  FAIL %s:%d: %s == %ld, expected %ld\n", __FILE__, __LINE__, #a, _a, _b); } } while (0)

#define TARGET 32
#define TRIGGER 31
#define PAYLOAD_A 32       // phase A keeps the v2 default (payload_id = target_id)
#define PAYLOAD_B 0x7E1    // phase B gets its own ID
#define WORDS 8            // 16-byte payload
#define CYCLE_US 5000u

static pio_hw_t fake_pio;

// A valid FlexRay frame (header CRC and frame CRC correct).
static uint16_t make_frame(uint8_t *out, uint16_t id, uint8_t cycle, uint8_t words, const uint8_t *payload)
{
    out[0] = (uint8_t)(0x20 | ((id >> 8) & 0x07));   // null frame indicator set = data frame
    out[1] = (uint8_t)id;
    out[2] = (uint8_t)(words << 1);
    out[3] = 0;
    out[4] = 0;
    uint16_t hcrc = calculate_flexray_header_crc(out);
    out[2] |= (uint8_t)((hcrc >> 10) & 1);
    out[3] = (uint8_t)(hcrc >> 2);
    out[4] = (uint8_t)(((hcrc & 3) << 6) | (cycle & 0x3F));
    uint16_t len = (uint16_t)(5 + words * 2 + 3);
    memcpy(out + 5, payload, (size_t)words * 2);
    fix_flexray_frame_crc(out, len);
    return len;
}

// --- splitting the receive ring into frames by their own length, not by when the frame-end interrupt ran ---

typedef struct { uint16_t ids[16]; uint8_t n; } seen_t;
static void on_frame(void *ctx, flexray_frame_t *f, const uint8_t *raw, uint16_t flen)
{
    (void)raw; (void)flen;
    seen_t *s = (seen_t *)ctx;
    if (s->n < 16) s->ids[s->n++] = f->frame_id;
}

static uint16_t three_frames(uint8_t *buf)
{
    uint8_t pl[64] = {1, 2, 3};
    uint16_t n = make_frame(buf, 58, 4, 4, pl);
    n += make_frame(buf + n, 59, 4, 16, pl);   // 40 bytes, like the Volvo's frame 59
    n += make_frame(buf + n, 60, 4, 2, pl);
    return n;
}

static void test_parse_split_anywhere(void)
{
    // however the bytes are cut into slices, every frame comes out once: a partial frame waits for the rest
    uint8_t buf[200];
    uint16_t total = three_frames(buf);
    for (uint16_t cut = 1; cut < total; cut++) {
        seen_t seen = {0};
        uint32_t invalid = 0;
        uint8_t work[300];
        uint16_t used = rx_parse(buf, cut, FROM_FR1, on_frame, &seen, &invalid);
        uint16_t keep = (uint16_t)(cut - used);
        memcpy(work, buf + used, keep);
        memcpy(work + keep, buf + cut, (size_t)(total - cut));
        used = rx_parse(work, (uint16_t)(keep + total - cut), FROM_FR1, on_frame, &seen, &invalid);
        CHECK_EQ(used, keep + total - cut);
        CHECK_EQ(seen.n, 3);
        CHECK_EQ(seen.ids[0] == 58 && seen.ids[1] == 59 && seen.ids[2] == 60, true);
        CHECK_EQ(invalid, 0u);
    }
}

static void test_parse_resyncs_after_garbage(void)
{
    // bytes that aren't a frame are counted once and skipped; the frames after them still come out
    uint8_t buf[220] = {0x55, 0x01, 0xFE, 0x33};
    uint16_t n = (uint16_t)(4 + three_frames(buf + 4));
    seen_t seen = {0};
    uint32_t invalid = 0;
    CHECK_EQ(rx_parse(buf, n, FROM_FR1, on_frame, &seen, &invalid), n);
    CHECK_EQ(seen.n, 3);
    CHECK_EQ(invalid, 1u);
}

static void test_parse_trailing_bytes(void)
{
    // dynamic-segment frames end with 1-2 extra bytes in the ring (the trailing sequence): skipped, not counted
    uint8_t pl[64] = {1, 2, 3};
    uint8_t buf[200];
    uint16_t n = make_frame(buf, 104, 4, 4, pl);
    buf[n++] = 0x00;
    buf[n++] = 0x7F;
    n += make_frame(buf + n, 105, 4, 4, pl);
    buf[n++] = 0x01;
    seen_t seen = {0};
    uint32_t invalid = 0;
    uint16_t used = rx_parse(buf, n, FROM_FR1, on_frame, &seen, &invalid);
    CHECK_EQ(seen.n, 2);
    CHECK_EQ(invalid, 0u);
    CHECK_EQ(used, n - 1);   // the last byte waits: it could be the start of a frame
    // 3 or more aren't a trailer
    uint8_t junk[200] = {0, 0x7F, 0x55};
    uint16_t m = (uint16_t)(3 + make_frame(junk + 3, 105, 4, 4, pl));
    seen.n = 0;
    CHECK_EQ(rx_parse(junk, m, FROM_FR1, on_frame, &seen, &invalid), m);
    CHECK_EQ(seen.n, 1);
    CHECK_EQ(invalid, 1u);
}

static void test_frame_end_header_after_trailer(void)
{
    uint8_t pl[64] = {1, 2, 3};
    uint8_t buf[256] = {0};
    uint16_t n = make_frame(buf, 104, 4, 4, pl);
    buf[n++] = 0x00;
    buf[n++] = 0x7F;
    uint16_t second = n;
    n += make_frame(buf + n, 105, 4, 4, pl);
    uint32_t start = 0;
    uint8_t header[5];
    CHECK_EQ(rx_frame_end_header(buf, 255, &start, 16, header), true);
    CHECK_EQ(rx_frame_end_header(buf, 255, &start, n, header), true);
    CHECK_EQ(((header[0] & 7) << 8) | header[1], 105);
    CHECK_EQ(start, (uint32_t)(second + 16));
}

static void test_frame_end_header_by_length(void)
{
    // the interrupt for frame 58 ran late: the first bytes of 59 are in already. The header is still 58's, and the
    // next frame starts where 58 ends, not where the interrupt was
    uint8_t lin[200];   // the three frames, starting 6 bytes before the end of a 256-byte ring
    uint16_t t = three_frames(lin);
    uint8_t wrapped[256] = {0};
    for (uint16_t i = 0; i < t; i++) wrapped[(250 + i) & 255] = lin[i];
    uint32_t start = 250, len58 = 5 + 8 + 3;
    uint8_t header[5];
    CHECK_EQ(rx_frame_end_header(wrapped, 255, &start, (250 + len58 + 3) & 255, header), true);
    CHECK_EQ(((header[0] & 7) << 8) | header[1], 58);
    CHECK_EQ(start, (250 + len58) & 255);
    // then 59 ends, on time
    CHECK_EQ(rx_frame_end_header(wrapped, 255, &start, (250 + len58 + 40) & 255, header), true);
    CHECK_EQ(((header[0] & 7) << 8) | header[1], 59);
    // nothing complete and valid at start: the caller falls back
    uint32_t bad = 0;
    uint8_t zeros[256] = {0};
    CHECK_EQ(rx_frame_end_header(zeros, 255, &bad, 40, header), false);
}

// Genuine frame-32 content: byte 0 = cycle, byte 1 = 0xA0/0xB0/0x00 phase tag.
static void genuine_payload(uint8_t cycle, uint8_t *p)
{
    memset(p, 0x11, WORDS * 2);
    p[0] = cycle;
    p[1] = (cycle & 7) == 2 ? 0xA0 : (cycle & 3) == 1 ? 0xB0 : 0x00;
}

static void reset_all(void)
{
    memset(injection_channels, 0, sizeof(injection_channels));
    memset(injected_seq_seen, 0, sizeof(injected_seq_seen));
    stub_injection_count = 0;
    stub_tx_fifo_level = 0;
    stub_now_us = 1000000u;
    injector_set_enabled(true);
}

// One cycle on the bus: trigger 31 ends (arming point), the injector's guard runs,
// then the genuine 32 is received from the vehicle side. present_trigger = false
// models a lost trigger frame.
static void run_cycle(uint8_t cycle, bool present_trigger)
{
    stub_now_us += CYCLE_US;
    uint8_t frame[300];
    uint8_t pl[WORDS * 2];
    memset(pl, 0x55, sizeof(pl));
    if (present_trigger) {
        make_frame(frame, TRIGGER, cycle, WORDS, pl);
        injection_on_frame_end(frame);
    }
    injection_guard_task();
    genuine_payload(cycle, pl);
    uint16_t len = make_frame(frame, TARGET, cycle, WORDS, pl);
    injection_channel_observe_frame(FROM_FR2, TARGET, cycle, len, frame);
    injection_guard_task();
}

static injection_cfg_result_t cfg(uint16_t payload_id, uint8_t mask, uint8_t base)
{
    return injection_channel_configure(payload_id, TARGET, TRIGGER, FROM_FR2, INJECT_DIRECTION_TO_FR1, mask, base,
                                       false, 0, 0, 0, NULL);
}

static void configure_phases(void)
{
    CHECK_EQ(cfg(PAYLOAD_A, 0x07, 2), INJ_CFG_OK);
    CHECK_EQ(cfg(PAYLOAD_B, 0x03, 1), INJ_CFG_OK);
}

static bool submit(uint16_t payload_id, uint8_t tag)
{
    uint8_t p[WORDS * 2];
    memset(p, tag, sizeof(p));
    return injection_channel_submit_payload(payload_id, p, sizeof(p));
}

static uint8_t inj_cycle(int i) { return stub_injections[i].bytes[4] & 0x3F; }
static uint8_t inj_byte0(int i) { return stub_injections[i].bytes[5]; }

static void funnel(int idx, injection_channel_funnel_t *f) { injection_channel_get_funnel((uint8_t)idx, f); }

// ---------------------------------------------------------------------------

static void test_cycle_set_math(void)
{
    CHECK(!injection_cycle_sets_intersect(0x07, 2, 0x03, 1));   // phase A vs phase B
    CHECK(injection_cycle_sets_intersect(0x07, 2, 0x03, 2));    // cycle 2 in both
    CHECK(injection_cycle_sets_intersect(0x07, 2, 0x01, 0));    // even cycles include 2
    CHECK(injection_cycle_sets_intersect(0x00, 0, 0x3F, 17));   // "every cycle" meets everything
    CHECK(!injection_cycle_sets_intersect(0x3F, 1, 0x3F, 2));
    CHECK(injection_cycle_sets_intersect(0x01, 1, 0x02, 0));    // odd cycles with bit 1 clear: 1, 5, ...
    // Brute-force agreement with the definition for a sample of masks.
    for (int m1 = 0; m1 < 64; m1 += 5) for (int b1 = 0; b1 < 64; b1++) {
        if (b1 & ~m1) continue;
        for (int m2 = 0; m2 < 64; m2 += 7) for (int b2 = 0; b2 < 64; b2++) {
            if (b2 & ~m2) continue;
            bool brute = false;
            for (int c = 0; c < 64 && !brute; c++) brute = (c & m1) == b1 && (c & m2) == b2;
            if (brute != injection_cycle_sets_intersect((uint8_t)m1, (uint8_t)b1, (uint8_t)m2, (uint8_t)b2)) {
                CHECK(false);
                return;
            }
        }
    }
}

static void test_disjoint_and_overlapping_channels(void)
{
    reset_all();
    configure_phases();
    CHECK_EQ(cfg(0x7E2, 0x01, 0), INJ_CFG_CYCLE_OVERLAP);   // even cycles hit phase A's cycle 2
    CHECK_EQ(cfg(0x7E2, 0x07, 5), INJ_CFG_CYCLE_OVERLAP);   // cycle 5 is phase B
    CHECK_EQ(cfg(0x7E2, 0x00, 0), INJ_CFG_CYCLE_OVERLAP);   // every cycle
    CHECK_EQ(cfg(0x7E2, 0x07, 3), INJ_CFG_OK);              // cycle 3 mod 8: free
    CHECK_EQ(cfg(0x7E3, 0x07, 0), INJ_CFG_OK);              // 4 channels in use
    CHECK_EQ(injection_channel_configure(0x7E4, 40, 39, FROM_FR2, INJECT_DIRECTION_TO_FR1, 0, 0, false, 0, 0, 0,
                                         NULL), INJ_CFG_NO_SPACE);
    // Reconfiguring an existing channel in place excludes it from its own overlap check.
    CHECK_EQ(cfg(PAYLOAD_B, 0x03, 1), INJ_CFG_OK);
    // ...but moving it onto another channel's cycles is rejected.
    CHECK_EQ(cfg(PAYLOAD_B, 0x07, 2), INJ_CFG_CYCLE_OVERLAP);
}

static void test_payload_id_rules(void)
{
    reset_all();
    configure_phases();
    // payload_id already used by a channel on another frame
    CHECK_EQ(injection_channel_configure(PAYLOAD_B, 40, 39, FROM_FR2, INJECT_DIRECTION_TO_FR1, 0, 0, false, 0, 0, 0,
                                         NULL), INJ_CFG_ID_IN_USE);
    // payload_id equal to another channel's target_id (ID 32 means frame 32's channels)
    CHECK_EQ(injection_channel_configure(TARGET, 40, 39, FROM_FR2, INJECT_DIRECTION_TO_FR1, 0, 0, false, 0, 0, 0,
                                         NULL), INJ_CFG_ID_IN_USE);
    // target_id equal to another target's channel's payload_id
    CHECK_EQ(injection_channel_configure(0x100, PAYLOAD_B, 39, FROM_FR2, INJECT_DIRECTION_TO_FR1, 0, 0, false, 0, 0,
                                         0, NULL), INJ_CFG_ID_IN_USE);
    // out-of-range IDs / bad cycle base
    CHECK_EQ(cfg(0, 0x07, 3), INJ_CFG_BAD_ARG);
    CHECK_EQ(cfg(0x800, 0x07, 3), INJ_CFG_BAD_ARG);
    CHECK_EQ(cfg(0x7E5, 0x07, 0x41), INJ_CFG_BAD_ARG);
    CHECK_EQ(cfg(0x7E5, 0x03, 4), INJ_CFG_BAD_ARG);
    // an unrelated frame with its own default ID is fine
    CHECK_EQ(injection_channel_configure(40, 40, 39, FROM_FR2, INJECT_DIRECTION_TO_FR1, 0, 0, false, 0, 0, 0, NULL),
             INJ_CFG_OK);
}

static void test_genuine_passthrough_when_slot_empty(void)
{
    reset_all();
    configure_phases();
    for (uint8_t c = 0; c < 16; c++) run_cycle(c, true);   // templates for both phases, no payloads
    CHECK_EQ(stub_injection_count, 0);
    injection_channel_funnel_t fa, fb;
    funnel(0, &fa);
    funnel(1, &fb);
    CHECK_EQ(fa.full_match, 2);    // cycles 2, 10
    CHECK_EQ(fb.full_match, 4);    // cycles 1, 5, 9, 13
    CHECK_EQ(fa.inject_fire + fb.inject_fire, 0);

    // Only phase A gets a payload: B's cycles still relay the genuine frame.
    submit(PAYLOAD_A, 0xAA);       // template is cycle 10 -> for cycle 18
    for (uint8_t c = 16; c < 24; c++) run_cycle(c, true);
    CHECK_EQ(stub_injection_count, 1);
    CHECK_EQ(inj_cycle(0), 18);
    CHECK_EQ(inj_byte0(0), 0xAA);
}

static void test_same_window_routing(void)
{
    reset_all();
    configure_phases();
    run_cycle(0, true);
    run_cycle(1, true);    // phase B genuine
    run_cycle(2, true);    // phase A genuine
    // Both payloads land in the same 10 ms host window, after cycle 2.
    CHECK(submit(PAYLOAD_A, 0xAA));   // built from cycle 2 -> for cycle 10
    CHECK(submit(PAYLOAD_B, 0xBB));   // built from cycle 1 -> for cycle 5
    for (uint8_t c = 3; c < 16; c++) run_cycle(c, true);

    CHECK_EQ(stub_injection_count, 2);
    CHECK_EQ(inj_cycle(0), 5);
    CHECK_EQ(inj_byte0(0), 0xBB);
    CHECK_EQ(inj_cycle(1), 10);
    CHECK_EQ(inj_byte0(1), 0xAA);
    // The injected frames carry frame 32's header with the right cycle and valid CRCs.
    for (int i = 0; i < stub_injection_count; i++) {
        flexray_frame_t f;
        CHECK(parse_frame_from_slice(stub_injections[i].bytes, (uint16_t)stub_injections[i].len, FROM_FR2, &f));
        CHECK(is_valid_frame(&f, stub_injections[i].bytes));
        CHECK_EQ(f.frame_id, TARGET);
    }
    injection_channel_funnel_t fa, fb;
    funnel(0, &fa);
    funnel(1, &fb);
    CHECK_EQ(fa.inject_fire, 1);
    CHECK_EQ(fb.inject_fire, 1);
    CHECK_EQ(fa.payload_rx, 1);
    CHECK_EQ(fb.payload_rx, 1);
    CHECK_EQ(fa.stale + fb.stale, 0);
}

static void test_back_to_back_cycles(void)
{
    reset_all();
    configure_phases();
    for (uint8_t c = 0; c < 8; c++) run_cycle(c, true);   // templates: B from cycle 5, A from cycle 2
    // Payloads for cycle 9 (B) and cycle 10 (A): back to back, 5 ms apart.
    CHECK(submit(PAYLOAD_B, 0xBB));
    CHECK(submit(PAYLOAD_A, 0xAA));
    run_cycle(8, true);
    run_cycle(9, true);
    run_cycle(10, true);
    CHECK_EQ(stub_injection_count, 2);
    CHECK_EQ(inj_cycle(0), 9);
    CHECK_EQ(inj_byte0(0), 0xBB);
    CHECK_EQ(inj_cycle(1), 10);
    CHECK_EQ(inj_byte0(1), 0xAA);

    // Shared hardware: if B's frame were somehow still queued toward FR1 at A's
    // trigger, A must not re-point the DMA under it (and must not consume its payload).
    for (uint8_t c = 11; c < 14; c++) run_cycle(c, true);
    CHECK(submit(PAYLOAD_B, 0xB2));   // built from cycle 13 -> for cycle 17
    CHECK(submit(PAYLOAD_A, 0xA2));   // built from cycle 10 -> for cycle 18
    for (uint8_t c = 14; c < 17; c++) run_cycle(c, true);
    injection_channel_funnel_t fa_before, fa_after;
    funnel(0, &fa_before);
    stub_tx_fifo_level = 50;          // B's frame stays queued
    stub_now_us += CYCLE_US;
    uint8_t frame[300], pl[WORDS * 2];
    memset(pl, 0x55, sizeof(pl));
    make_frame(frame, TRIGGER, 17, WORDS, pl);
    injection_on_frame_end(frame);    // B arms for cycle 17
    CHECK_EQ(stub_injection_count, 3);
    stub_now_us += 200;               // within the 1 ms arm timeout: still armed
    injection_guard_task();
    make_frame(frame, TRIGGER, 18, WORDS, pl);
    injection_on_frame_end(frame);    // A's trigger while B is queued: A must wait
    CHECK_EQ(stub_injection_count, 3);
    CHECK_EQ(inj_byte0(2), 0xB2);
    funnel(0, &fa_after);
    CHECK_EQ(fa_after.not_armed - fa_before.not_armed, 1);
    CHECK_EQ(fa_after.inject_fire, fa_before.inject_fire);
    stub_tx_fifo_level = 0;
    injection_guard_task();
}

static void test_never_cross_phase(void)
{
    reset_all();
    configure_phases();
    for (uint8_t c = 0; c < 8; c++) run_cycle(c, true);
    CHECK(submit(PAYLOAD_B, 0xBB));   // for cycle 9
    run_cycle(8, true);
    run_cycle(9, false);              // B's trigger lost: its payload must not go anywhere else
    run_cycle(10, true);              // A's cycle: nothing for A, and B's payload must not appear
    run_cycle(11, true);
    run_cycle(12, true);
    run_cycle(13, true);              // B's next cycle: the old payload is for 9, so stale
    CHECK_EQ(stub_injection_count, 0);
    injection_channel_funnel_t fa, fb;
    funnel(0, &fa);
    funnel(1, &fb);
    CHECK_EQ(fb.stale, 1);
    CHECK_EQ(fa.stale, 0);
    CHECK_EQ(fa.inject_fire, 0);

    // A payload sent on target 32 goes to phase A only, never B.
    run_cycle(14, true);
    run_cycle(15, true);
    run_cycle(16, true);
    CHECK(submit(TARGET, 0xAA));      // phase A (payload_id 32), built from cycle 10 -> for cycle 18
    for (uint8_t c = 17; c < 32; c++) run_cycle(c, true);
    for (int i = 0; i < stub_injection_count; i++) {
        CHECK_EQ(inj_cycle(i) & 7, 2);
        CHECK_EQ(inj_byte0(i), 0xAA);
    }
    CHECK_EQ(stub_injection_count, 1);
}

static void test_payload_counters(void)
{
    reset_all();
    configure_phases();
    CHECK(!submit(PAYLOAD_B, 0xBB));  // no genuine phase-B frame yet
    for (uint8_t c = 0; c < 4; c++) run_cycle(c, true);
    CHECK(submit(PAYLOAD_B, 0x01));   // for cycle 5
    CHECK(submit(PAYLOAD_B, 0x02));   // replaces it before cycle 5
    CHECK(!submit(0x7E9, 0x03));      // nobody's ID: ignored, not counted anywhere
    run_cycle(4, true);
    run_cycle(5, true);
    CHECK_EQ(stub_injection_count, 1);
    CHECK_EQ(inj_byte0(0), 0x02);
    injection_channel_funnel_t fb;
    funnel(1, &fb);
    CHECK_EQ(fb.payload_rx, 2);
    CHECK_EQ(fb.payload_overwritten, 1);
    CHECK_EQ(fb.payload_rejected, 1);
    // Each payload is used once: no new payload -> cycle 9 relays the genuine frame.
    for (uint8_t c = 6; c < 10; c++) run_cycle(c, true);
    CHECK_EQ(stub_injection_count, 1);
}

static void test_unconfigure(void)
{
    reset_all();
    configure_phases();
    CHECK_EQ(injection_channel_unconfigure(PAYLOAD_B), 1);   // by payload_id: just phase B
    injection_channel_funnel_t fa, fb;
    funnel(0, &fa);
    funnel(1, &fb);
    CHECK(fa.configured);
    CHECK(!fb.configured);
    configure_phases();   // B comes back (A reconfigured in place)
    CHECK_EQ(cfg(0x7E2, 0x07, 3), INJ_CFG_OK);
    CHECK_EQ(injection_channel_unconfigure(TARGET), 1);      // 32 is phase A's payload_id: only A
    CHECK_EQ(injection_channel_unconfigure(0x7E1), 1);
    // With no channel whose payload_id is the target, the target ID removes all its channels.
    CHECK_EQ(cfg(0x7E5, 0x07, 2), INJ_CFG_OK);
    CHECK_EQ(injection_channel_unconfigure(TARGET), 2);
    CHECK_EQ(injection_channel_unconfigure(TARGET), 0);
}

// --- CAN-FD command layer (wire format) ---

static uint8_t cmd(uint8_t opcode, const uint8_t *args, uint8_t n, uint8_t *reply, uint8_t *reply_len)
{
    uint8_t f[64] = {CTRL_PROTO_VERSION, opcode, 7, n};
    memcpy(f + 4, args, n);
    *reply_len = canfd_link_dispatch_cmd(f, (uint8_t)(4 + n), reply);
    return reply[2];
}

static uint8_t v2_fields(uint8_t *a, uint16_t target, uint8_t mask, uint8_t base)
{
    uint8_t f[] = {0x20, 12, (uint8_t)target, (uint8_t)(target >> 8), TRIGGER, 0, FROM_FR2, INJECT_DIRECTION_TO_FR1,
                   mask, base, 0, 0, 0, 0};
    memcpy(a, f, sizeof(f));
    return sizeof(f);
}

static uint8_t v3_fields(uint8_t *a, uint16_t target, uint8_t mask, uint8_t base, uint16_t payload_id)
{
    uint8_t n = v2_fields(a, target, mask, base);
    a[0] = 0x30;
    a[1] = 14;
    a[n++] = (uint8_t)payload_id;
    a[n++] = (uint8_t)(payload_id >> 8);
    return n;
}

static void test_wire_v2_v3(void)
{
    reset_all();
    uint8_t a[32], r[64], rl;

    // v2 exactly as today: payload_id = target_id; re-send reconfigures in place.
    uint8_t n = v2_fields(a, TARGET, 0x07, 2);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_OK);
    CHECK_EQ(rl, 5);
    CHECK_EQ(r[3], 0);      // channel 0
    CHECK_EQ(r[4], INJ_CFG_OK);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_OK);
    CHECK_EQ(r[3], 0);
    // v2 with trailing bytes still works (ignored).
    a[1] = 13; a[n] = 0x99;
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, (uint8_t)(n + 1), r, &rl), ST_OK);
    // v2 short is BAD_LENGTH, v1 is BAD_VERSION.
    n = v2_fields(a, TARGET, 0x07, 2);
    a[1] = 11;
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, (uint8_t)(n - 1), r, &rl), ST_BAD_LENGTH);
    a[0] = 0x10; a[1] = 12;
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_BAD_VERSION);

    // v3 phase B on its own payload_id.
    n = v3_fields(a, TARGET, 0x03, 1, PAYLOAD_B);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_OK);
    CHECK_EQ(r[3], 1);
    // v3 with only 12 field bytes is BAD_LENGTH.
    a[1] = 12;
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, (uint8_t)(n - 2), r, &rl), ST_BAD_LENGTH);
    // Overlap -> BAD_ARG with reason 2.
    n = v3_fields(a, TARGET, 0x01, 0, 0x7E2);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_BAD_ARG);
    CHECK_EQ(r[3], 0xFF);
    CHECK_EQ(r[4], INJ_CFG_CYCLE_OVERLAP);
    // A v2 configure overlapping a v3 channel on the same target is also rejected.
    n = v2_fields(a, TARGET, 0x03, 1);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_BAD_ARG);
    CHECK_EQ(r[4], INJ_CFG_CYCLE_OVERLAP);
    // payload_id 0 in v3 means target_id (here: phase A's channel, reconfigured).
    n = v3_fields(a, TARGET, 0x07, 2, 0);
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_OK);
    CHECK_EQ(r[3], 0);
    // Duplicate payload_id on another frame -> BAD_ARG reason 3.
    n = v3_fields(a, 40, 0, 0, PAYLOAD_B);
    a[4] = 39;
    CHECK_EQ(cmd(CMD_CHANNEL_CONFIGURE, a, n, r, &rl), ST_BAD_ARG);
    CHECK_EQ(r[4], INJ_CFG_ID_IN_USE);

    // Status page 4 shows the two channels and how to tell them apart.
    uint8_t d[64];
    build_status_page(4, d);
    CHECK_EQ(d[4] | (d[5] << 8), PAYLOAD_A);
    CHECK_EQ(d[6] | (d[7] << 8), TARGET);
    CHECK_EQ(d[8], 0x07);
    CHECK_EQ(d[9], 2);
    CHECK_EQ(d[10] & 1, 1);
    CHECK_EQ(d[19] | (d[20] << 8), PAYLOAD_B);
    CHECK_EQ(d[23], 0x03);
    CHECK_EQ(d[24], 1);
    CHECK_EQ(d[25] & 0x0F, 0x01);   // configured, source FR2, toward FR1, no gate
    // Page 3 and 4 are accepted; 5 isn't.
    uint8_t pg = 4;
    CHECK_EQ(cmd(CMD_GET_STATUS, &pg, 1, r, &rl), ST_OK);
    pg = 5;
    CHECK_EQ(cmd(CMD_GET_STATUS, &pg, 1, r, &rl), ST_BAD_ARG);

    // Payload frames are routed by their 11-bit CAN ID.
    for (uint8_t c = 0; c < 3; c++) run_cycle(c, true);
    tcan_frame_t rx = {0};
    rx.id = PAYLOAD_B;
    rx.len = WORDS * 2;
    memset(rx.data, 0xBB, rx.len);
    handle_rx(&rx);
    rx.id = PAYLOAD_A;
    memset(rx.data, 0xAA, rx.len);
    handle_rx(&rx);
    for (uint8_t c = 3; c < 11; c++) run_cycle(c, true);
    CHECK_EQ(stub_injection_count, 2);
    CHECK_EQ(inj_cycle(0), 5);
    CHECK_EQ(inj_byte0(0), 0xBB);
    CHECK_EQ(inj_cycle(1), 10);
    CHECK_EQ(inj_byte0(1), 0xAA);

    // UNCONFIGURE replies with the number removed.
    uint8_t id[2] = {(uint8_t)PAYLOAD_B, (uint8_t)(PAYLOAD_B >> 8)};
    CHECK_EQ(cmd(CMD_CHANNEL_UNCONFIGURE, id, 2, r, &rl), ST_OK);
    CHECK_EQ(rl, 4);
    CHECK_EQ(r[3], 1);
}

static void test_subscribe_same_frame_two_phases(void)
{
    reset_all();
    uint8_t a[2 + 8] = {SUB_MODE_LIST_REPLACE, 2, TARGET, 0, 0x07, 2, TARGET, 0, 0x03, 1};
    uint8_t r[64], rl;
    CHECK_EQ(cmd(CMD_SUBSCRIBE, a, sizeof(a), r, &rl), ST_OK);
    CHECK_EQ(sub_count, 2);
    for (uint8_t c = 0; c < 64; c++) {
        bool want = (c & 7) == 2 || (c & 3) == 1;
        CHECK_EQ(subscribed(TARGET, c), want);
    }
    // 14 entries fit in one CMD frame; 64 in total.
    uint8_t big[2 + 14 * 4];
    big[0] = SUB_MODE_LIST_REPLACE;
    big[1] = 14;
    for (int i = 0; i < 14; i++) {
        big[2 + i * 4] = (uint8_t)(100 + i); big[3 + i * 4] = 0; big[4 + i * 4] = 0; big[5 + i * 4] = 0;
    }
    CHECK_EQ(cmd(CMD_SUBSCRIBE, big, sizeof(big), r, &rl), ST_OK);
    CHECK_EQ(sub_count, 14);
}

int main(void)
{
    setup_forwarder_with_injector(&fake_pio, 0, 1, 2, 3);
    struct { const char *name; void (*fn)(void); } tests[] = {
        {"parse: frames cut anywhere", test_parse_split_anywhere},
        {"parse: resync after garbage", test_parse_resyncs_after_garbage},
        {"frame end: header by length", test_frame_end_header_by_length},
        {"parse: dynamic-segment trailing bytes", test_parse_trailing_bytes},
        {"frame end: after trailing bytes", test_frame_end_header_after_trailer},
        {"cycle set math", test_cycle_set_math},
        {"disjoint / overlapping channels", test_disjoint_and_overlapping_channels},
        {"payload_id rules", test_payload_id_rules},
        {"genuine passthrough when a slot is empty", test_genuine_passthrough_when_slot_empty},
        {"same-window payload routing", test_same_window_routing},
        {"back-to-back cycles 9 (B) / 10 (A)", test_back_to_back_cycles},
        {"never cross phase", test_never_cross_phase},
        {"payload counters", test_payload_counters},
        {"unconfigure", test_unconfigure},
        {"wire: v2 compat + v3 + status page 4", test_wire_v2_v3},
        {"subscribe: same frame, two phases", test_subscribe_same_frame_two_phases},
    };
    for (size_t i = 0; i < sizeof(tests) / sizeof(tests[0]); i++) {
        int before = failures;
        tests[i].fn();
        printf("%s %s\n", failures == before ? "ok  " : "FAIL", tests[i].name);
    }
    printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
