#ifndef LOG_STREAM_H
#define LOG_STREAM_H

#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

// stream the box's console log to the comma over CAN-FD (LOG frames, see docs/canfd_protocol.md)
//
// A small stdio driver copies everything printed on the console into a ring
// buffer, always, so enabling the stream also delivers recent history (e.g. the
// boot log).

#define LOG_LEVEL_OFF     0   // nothing sent
#define LOG_LEVEL_NORMAL  1   // stream the normal console log
#define LOG_LEVEL_VERBOSE 2   // ... plus extra debug messages (LOG_VERBOSE)
#define LOG_LEVEL_MAX     LOG_LEVEL_VERBOSE

// Register the capture driver. Call right after stdio_init_all().
void log_stream_init(void);

void log_stream_set_level(uint8_t level);
uint8_t log_stream_level(void);

// While true, console output is not captured into the ring. The CAN-FD send
// path for LOG frames runs with this set, so nothing it prints (now or after
// future edits, e.g. an error message in the TX driver) can feed back into the
// stream and saturate the bus. Core0 only.
void log_stream_suppress_capture(bool suppress);

// Build the next LOG frame payload: [seq][flags][utf-8 text ...][0x00].
// flags b0 = log bytes were lost (ring overflow) before this chunk.
// Returns the payload length, or 0 if there is nothing to send.
uint8_t log_stream_next_frame(uint8_t *out);

// Extra debug output, only produced at LOG_LEVEL_VERBOSE.
#define LOG_VERBOSE(...) \
    do { if (log_stream_level() >= LOG_LEVEL_VERBOSE) printf(__VA_ARGS__); } while (0)

#endif // LOG_STREAM_H
