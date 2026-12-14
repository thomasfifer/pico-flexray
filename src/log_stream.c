#include "log_stream.h"

#include <string.h>
#include "pico/stdlib.h"
#include "pico/stdio/driver.h"
#include "pico/critical_section.h"

#define LOG_RING_SIZE   8192u   // power of two
#define LOG_FRAME_TEXT  61u     // 64 - seq - flags - NUL terminator

static char ring[LOG_RING_SIZE];
static volatile uint32_t head;  // total bytes ever written
static volatile uint32_t tail;  // total bytes ever consumed
static bool lost;               // bytes dropped since the last frame
static uint8_t seq;
static volatile uint8_t level = LOG_LEVEL_OFF;
static volatile bool capture_suppressed;
static critical_section_t lock;

_Static_assert((LOG_RING_SIZE & (LOG_RING_SIZE - 1)) == 0, "LOG_RING_SIZE must be a power of two");

static void capture_out_chars(const char *buf, int len)
{
    if (capture_suppressed) {
        return;   // still reaches USB/UART through the other stdio drivers
    }
    critical_section_enter_blocking(&lock);
    for (int i = 0; i < len; i++) {
        if (buf[i] == '\r') {
            continue;   // CR/LF translation from other drivers; '\n' is enough here
        }
        if (head - tail >= LOG_RING_SIZE) {
            tail++;     // overwrite the oldest byte
            lost = true;
        }
        ring[head & (LOG_RING_SIZE - 1)] = buf[i];
        head++;
    }
    critical_section_exit(&lock);
}

static stdio_driver_t capture_driver = {
    .out_chars = capture_out_chars,
};

void log_stream_init(void)
{
    critical_section_init(&lock);
    stdio_set_driver_enabled(&capture_driver, true);
}

void log_stream_set_level(uint8_t new_level)
{
    if (new_level > LOG_LEVEL_MAX) {
        new_level = LOG_LEVEL_MAX;
    }
    level = new_level;
}

uint8_t log_stream_level(void)
{
    return level;
}

void log_stream_suppress_capture(bool suppress)
{
    capture_suppressed = suppress;
}

uint8_t log_stream_next_frame(uint8_t *out)
{
    critical_section_enter_blocking(&lock);
    uint32_t avail = head - tail;
    if (avail == 0) {
        critical_section_exit(&lock);
        return 0;
    }
    uint32_t n = avail < LOG_FRAME_TEXT ? avail : LOG_FRAME_TEXT;

    // Prefer to end the chunk at a line break, and never split a UTF-8
    // multi-byte sequence (the comma concatenates chunks anyway, but this keeps
    // each frame decodable on its own).
    if (avail > LOG_FRAME_TEXT) {
        uint32_t cut = n;
        for (uint32_t i = n; i > n / 2; i--) {
            if (ring[(tail + i - 1) & (LOG_RING_SIZE - 1)] == '\n') {
                cut = i;
                break;
            }
        }
        if (cut == n) {
            // No line break: back off continuation bytes (10xxxxxx) and the lead
            // byte of a sequence that would be cut.
            while (cut > 1 && (ring[(tail + cut) & (LOG_RING_SIZE - 1)] & 0xC0) == 0x80) {
                cut--;
            }
        }
        n = cut;
    }

    out[0] = seq++;
    out[1] = lost ? 1 : 0;
    lost = false;
    for (uint32_t i = 0; i < n; i++) {
        out[2 + i] = (uint8_t)ring[(tail + i) & (LOG_RING_SIZE - 1)];
    }
    out[2 + n] = 0;   // NUL terminator
    tail += n;
    critical_section_exit(&lock);
    return (uint8_t)(3 + n);
}
