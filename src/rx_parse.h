#ifndef RX_PARSE_H
#define RX_PARSE_H

#include <stdbool.h>
#include <stdint.h>
#include "flexray_frame.h"

// Dynamic-segment frames are followed in the ring by up to this many bytes of their trailing sequence
#define RX_TRAILER_MAX 2u

// Frame boundaries in the receive rings come from the frames' own length fields, never from when the streamer's
// frame-end interrupt ran: run late, it took the first bytes of the next frame into the previous slice, and that next
// frame was lost (seen on an XC40: ~1-4 bytes of the frame right after an injection trigger, up to ~35 frames/s).

// Splits buf into frames by their length fields and calls on_frame for each valid one. Bytes that aren't a valid frame
// are skipped one at a time until one is found again; each such run counts once in *invalid. Returns the bytes used:
// the rest is the start of a frame that hasn't all arrived, to pass again with the bytes that follow it.
uint16_t rx_parse(const uint8_t *buf, uint16_t len, uint8_t source,
                  void (*on_frame)(void *ctx, flexray_frame_t *frame, const uint8_t *raw, uint16_t frame_len), void *ctx,
                  uint32_t *invalid);

// Streamer interrupt: the header of the frame that just ended on one side, found at *start (where that side's next
// frame should begin) by length rather than by the DMA position when the interrupt ran. Moves *start past it. False
// if there's no complete frame with a valid header at *start; the caller then falls back to the DMA position.
bool rx_frame_end_header(const volatile uint8_t *ring, uint32_t mask, uint32_t *start, uint32_t now, uint8_t header[5]);

#endif
