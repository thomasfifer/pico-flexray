#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/flash.h"
#include "hardware/clocks.h"
#include "hardware/watchdog.h"
#include "hardware/regs/addressmap.h"

#include "board.h"
#include "fw_version.h"
#include "flexray_frame.h"
#include "panda_usb.h"
#include "flexray_bss_streamer.h"
#include "flexray_forwarder_with_injector.h"
#include "box_state.h"
#include "canfd_link.h"
#include "tcan4550.h"
#include "ota.h"
#include "log_stream.h"
#include "inventory.h"
#include "canfd_protocol.h"

// Firmware for the FlexRay harness box:
//   core1: PIO FlexRay streamer IRQs + the live-header injection poll loop
//   core0: everything else -- frame parsing, CAN-FD link to the comma
//          (heartbeat, control, forwarding, OTA), relay/fault state, USB bench
//          interface, console

#define HW_WATCHDOG_MS 1000

extern char __end__;

typedef struct {
    uint32_t total_notif;
    uint32_t seq_gap;
    uint32_t len_mismatch;
    uint32_t len_ok;
    uint32_t source_fr1;
    uint32_t source_fr2;
    uint32_t overflow_len;
    uint32_t zero_len;
} stream_stats_t;

static void print_stats(const stream_stats_t *s, uint32_t secs)
{
    static uint32_t prev_len_ok, prev_valid;
    uint32_t total_fps = (s->len_ok - prev_len_ok) / secs;
    uint32_t valid_fps = (g_flexray_rx_stats.valid_frames - prev_valid) / secs;
    prev_len_ok = s->len_ok;
    prev_valid = g_flexray_rx_stats.valid_frames;

    printf("Ring: notif=%lu seq_gap=%lu src[FR1=%lu FR2=%lu] len_ok=%lu len_mis=%lu overflow=%lu zero=%lu "
           "parse_fail=%lu valid=%lu null=%lu | fps[frames=%lu valid=%lu] notify_dropped=%lu\n",
           (unsigned long)s->total_notif, (unsigned long)s->seq_gap, (unsigned long)s->source_fr1,
           (unsigned long)s->source_fr2, (unsigned long)s->len_ok, (unsigned long)s->len_mismatch,
           (unsigned long)s->overflow_len, (unsigned long)s->zero_len,
           (unsigned long)g_flexray_rx_stats.parse_fail, (unsigned long)g_flexray_rx_stats.valid_frames,
           (unsigned long)g_flexray_rx_stats.null_frames, (unsigned long)total_fps, (unsigned long)valid_fps,
           (unsigned long)notify_queue_dropped());
    printf("Box: %s bypass_reason=%d ERRN1=%d ERRN2=%d injector=%d buy_pending=%d\n",
           box_is_mitm() ? "MITM" : "BYPASS", (int)box_bypass_reason(), box_errn_fr1_ok(), box_errn_fr2_ok(),
           injector_is_enabled(), ota_buy_pending());
    // CAN-FD link: TEC climbing to 128 with LEC 3 (ACK) means nothing on the wire acknowledges the box.
    tcan_status_t ts;
    tcan_get_status(&ts);
    printf("Link: ready=%d tec=%u rec=%u passive=%d bus_off=%d lec=%u dlec=%u tx=%lu rx=%lu rx_lost=%lu bo=%lu init_rec=%lu spierr=%lu\n",
           tcan_ready(), ts.tec, ts.rec, ts.error_passive, ts.bus_off, ts.last_error_code, ts.last_data_error_code,
           (unsigned long)ts.tx_count, (unsigned long)ts.rx_count, (unsigned long)ts.rx_lost_count,
           (unsigned long)ts.bus_off_count, (unsigned long)ts.init_recoveries, (unsigned long)ts.spi_error_count);
    if (tcan_ready()) {
        // PSR.ACT: 0 synchronizing (no 11 recessive bits seen yet), 1 idle, 2 receiving, 3 transmitting
        uint32_t psr, txbrp, txfqs;
        tcan_get_link_regs(&psr, &txbrp, &txfqs);
        printf("Link: psr=0x%08lx act=%lu txbrp=0x%08lx tx_fifo_free=%lu\n", (unsigned long)psr,
               (unsigned long)((psr >> 3) & 3u), (unsigned long)txbrp, (unsigned long)(txfqs & 0x3Fu));
    }

    injection_shared_funnel_t shared;
    injection_get_shared_funnel(&shared);
    static injection_shared_funnel_t shared_prev;
    printf("Injection shared funnel (/s): boundary=%lu stale=%lu header_read=%lu crc_fail=%lu\n",
           (unsigned long)((shared.boundary - shared_prev.boundary) / secs),
           (unsigned long)((shared.stale_boundary - shared_prev.stale_boundary) / secs),
           (unsigned long)((shared.header_read - shared_prev.header_read) / secs),
           (unsigned long)((shared.header_crc_fail - shared_prev.header_crc_fail) / secs));
    shared_prev = shared;

    // Comparing consecutive stages' rates pinpoints which stage stops seeing
    // traffic (see the funnel counters' comment in flexray_fowarder_with_injector.c).
    static injection_channel_funnel_t prev[MAX_INJECTION_CHANNELS];
    for (uint8_t i = 0; i < MAX_INJECTION_CHANNELS; i++) {
        injection_channel_funnel_t f;
        injection_channel_get_funnel(i, &f);
        if (!f.configured) {
            continue;
        }
        printf("Injection channel %u (target_id=0x%03X, /s): id_match=%lu full_match=%lu not_armed=%lu inject_fire=%lu\n",
               i, f.target_id,
               (unsigned long)((f.id_match - prev[i].id_match) / secs),
               (unsigned long)((f.full_match - prev[i].full_match) / secs),
               (unsigned long)((f.not_armed - prev[i].not_armed) / secs),
               (unsigned long)((f.inject_fire - prev[i].inject_fire) / secs));
        prev[i] = f;
    }
}

static void core1_entry(void)
{
    // Allow core0 to park this core during flash operations (OTA, settings,
    // TBYB buy). Those only ever happen while the relay is in bypass.
    flash_safe_execute_core_init();

    setup_stream(pio0, RXD_FR_1_PIN, TXEN_FR_2_PIN, RXD_FR_2_PIN, TXEN_FR_1_PIN);

    // Busy-poll the live-header injection watch (see injection_poll_task()'s
    // header comment); it returns immediately when injection is disabled.
    while (1) {
        injection_poll_task();
        core1_alive_counter++;
    }
}

// Drain FlexRay frame-end notifications from core1 and process the frames.
static void process_flexray(stream_stats_t *stats, uint32_t max_notifications)
{
    static uint16_t last_end_idx_fr1 = 0;
    static uint16_t last_end_idx_fr2 = 0;
    static uint32_t last_seq = 0;
    static uint8_t temp_buffer[MAX_FRAME_BUF_SIZE_BYTES];

    uint32_t encoded;
    while (max_notifications-- > 0 && notify_queue_pop(&encoded)) {
        notify_info_t info;
        notify_decode(encoded, &info);

        stats->total_notif++;
        if (stats->total_notif > 1 && ((info.seq - last_seq) & 0x3FFFF) != 1) stats->seq_gap++;
        last_seq = info.seq;

        volatile uint8_t *ring_base;
        uint16_t ring_mask, prev_end;
        uint8_t source;
        if (info.is_fr2) {
            stats->source_fr2++;
            ring_base = fr2_ring_buffer;
            ring_mask = FR2_RING_MASK;
            prev_end = last_end_idx_fr2;
            source = FROM_FR2;
        } else {
            stats->source_fr1++;
            ring_base = fr1_ring_buffer;
            ring_mask = FR1_RING_MASK;
            prev_end = last_end_idx_fr1;
            source = FROM_FR1;
        }

        uint16_t len = (uint16_t)((info.end_idx - prev_end) & ring_mask);
        if (info.is_fr2) last_end_idx_fr2 = info.end_idx;
        else last_end_idx_fr1 = info.end_idx;

        if (len == 0 || len > MAX_FRAME_BUF_SIZE_BYTES) {
            if (len == 0) stats->zero_len++;
            else stats->overflow_len++;
            continue;
        }

        uint16_t start = (uint16_t)((info.end_idx - len) & ring_mask);
        uint16_t first = (uint16_t)((len <= (ring_mask + 1 - start)) ? len : (ring_mask + 1 - start));
        memcpy(temp_buffer, (const void *)(ring_base + start), first);
        if (first < len) {
            memcpy(temp_buffer + first, (const void *)ring_base, (size_t)(len - first));
        }

        uint16_t pos = 0;
        while ((uint16_t)(len - pos) >= 8) {
            uint8_t *header = temp_buffer + pos;
            uint8_t payload_len_words = (header[2] >> 1) & 0x7F;
            uint16_t expected_len = (uint16_t)(5 + (payload_len_words * 2) + 3);
            if ((uint16_t)(len - pos) < expected_len) {
                stats->len_mismatch++;
                break;
            }
            stats->len_ok++;

            flexray_frame_t frame;
            if (!parse_frame_from_slice(header, expected_len, source, &frame)) {
                g_flexray_rx_stats.parse_fail++;
                pos = (uint16_t)(pos + 1);
                continue;
            }
            if (is_valid_frame(&frame, header)) {
                g_flexray_rx_stats.valid_frames++;
                try_cache_last_target_frame(frame.frame_id, frame.cycle_count, expected_len, header);
                injection_channel_observe_frame(frame.source, frame.frame_id, frame.cycle_count, expected_len, header);

                // Null frame indicator (header byte 0 bit 5) clear = null frame:
                // its payload carries no data, so don't forward it.
                bool null_frame = ((frame.indicators >> 2) & 1u) == 0;
                // The inventory counts null slots too. In bypass the halves are bridged, so the side is unknown.
                inventory_record(!box_is_mitm() ? FWD_SRC_BYPASS : (source == FROM_FR1 ? FWD_SRC_ECU : FWD_SRC_VEHICLE),
                                 frame.frame_id, frame.cycle_count, frame.payload_length_words, null_frame);
                if (null_frame) {
                    g_flexray_rx_stats.null_frames++;
                } else {
                    canfd_link_forward_frame(source, frame.frame_id, frame.cycle_count, frame.payload,
                                             (uint8_t)(frame.payload_length_words * 2));
                }
                panda_flexray_fifo_push(&frame);
            }
            pos = (uint16_t)(pos + expected_len);
        }
    }
}

int main(void)
{
    // Relay de-energized, transmitters blocked, TCAN reset held inactive --
    // before anything else, including clock setup.
    box_early_init();

    // 100 MHz: the PIO programs oversample the 10 Mbit/s FlexRay bus 10x with an
    // integer clock divider.
    bool clock_configured = set_sys_clock_khz(100000, true);

    // USB (panda vendor interface + optional CDC console) before stdio, since we
    // own TinyUSB init -- see PICO_STDIO_USB_ENABLE_TINYUSB_INIT.
    panda_usb_init();
    stdio_init_all();
    log_stream_init();   // capture the console from here on, incl. the boot log

    box_capture_reset_reason();
    printf("\n--- pico-flexray harness box fw %u.%u.%u (%08lx), hw 0x%02x ---\n",
           FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, (unsigned long)FW_GIT_HASH, BOARD_HW_ID);
    printf("sys clock %lu Hz%s, static RAM %lu B\n", (unsigned long)clock_get_hz(clk_sys),
           clock_configured ? "" : " (100 MHz request FAILED)",
           (unsigned long)((uintptr_t)&__end__ - (uintptr_t)SRAM_BASE));

    // FlexRay receive path. Transceivers are still in standby with their
    // transmitters blocked, so nothing reaches the bus yet.
    notify_queue_init();
    multicore_launch_core1(core1_entry);
    sleep_ms(50);
    setup_forwarder_with_injector(pio2, RXD_FR_1_PIN, TXD_FR_2_PIN, RXD_FR_2_PIN, TXD_FR_1_PIN);
    box_set_forwarder_ready();
    box_force_tx_off();   // PIO pin setup may have dropped the TXEN override

    // Needs core1 to be a flash-lockout victim (done first thing in core1_entry).
    ota_boot_init();

    canfd_link_init();

    box_transceivers_on();
    sleep_ms(50);
    box_boot_decide();

    bool watchdog_on = false;
    absolute_time_t next_stats = make_timeout_time_ms(5000);
    stream_stats_t stats = {0};

    while (true) {
        // Our own watchdog stays off while running an unconfirmed (TBYB) image:
        // the bootrom's TBYB watchdog is armed then, and must be allowed to
        // revert a bad update.
        if (!watchdog_on && !ota_buy_pending()) {
            watchdog_enable(HW_WATCHDOG_MS, true);
            watchdog_on = true;
        }
        if (watchdog_on) {
            watchdog_update();
        }

        panda_usb_task();
        process_flexray(&stats, 32);
        canfd_link_task();
        box_task();

        if (time_reached(next_stats)) {
            // Stats every second at the verbose log level, every 5 s otherwise.
            static uint32_t stats_secs = 5;
            print_stats(&stats, stats_secs);
            stats_secs = log_stream_level() >= LOG_LEVEL_VERBOSE ? 1 : 5;
            next_stats = make_timeout_time_ms(stats_secs * 1000);
        }
    }
}
