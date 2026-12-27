#include "rx_parse.h"

#include "pico/stdlib.h"

static inline uint16_t frame_len_of(const uint8_t *header)
{
    return (uint16_t)(5 + ((header[2] >> 1) & 0x7F) * 2 + 3);
}

static inline bool header_ok(const uint8_t *header)
{
    uint16_t embedded = (uint16_t)(((uint16_t)(header[2] & 0x01) << 10) | ((uint16_t)header[3] << 2) | ((header[4] >> 6) & 0x03));
    return calculate_flexray_header_crc(header) == embedded;
}

uint16_t rx_parse(const uint8_t *buf, uint16_t len, uint8_t source,
                  void (*on_frame)(void *ctx, flexray_frame_t *frame, const uint8_t *raw, uint16_t frame_len), void *ctx,
                  uint32_t *invalid)
{
    uint16_t pos = 0;
    uint16_t skipped = 0;   // bytes skipped since the last valid frame
    while ((uint16_t)(len - pos) >= 8) {
        const uint8_t *raw = buf + pos;
        uint16_t flen = frame_len_of(raw);
        bool header_valid = header_ok(raw);
        if (header_valid && (uint16_t)(len - pos) < flen) {
            break;   // a frame that hasn't all arrived yet
        }
        flexray_frame_t frame;
        if (header_valid && parse_frame_from_slice(raw, flen, source, &frame) && is_valid_frame(&frame, raw)) {
            if (skipped > RX_TRAILER_MAX) (*invalid)++;
            skipped = 0;
            on_frame(ctx, &frame, raw, flen);
            pos = (uint16_t)(pos + flen);
        } else {
            skipped++;
            pos++;
        }
    }
    if (skipped > RX_TRAILER_MAX) (*invalid)++;
    return pos;
}

bool __time_critical_func(rx_frame_end_header)(const volatile uint8_t *ring, uint32_t mask, uint32_t *start,
                                               uint32_t now, uint8_t header[5])
{
    // a dynamic-segment frame's trailing bytes may come before the next frame
    for (uint32_t skip = 0; skip <= RX_TRAILER_MAX; skip++) {
        uint32_t at = (*start + skip) & mask;
        uint32_t available = (now - at) & mask;
        if (available < 8 || available > mask + 1u - 8u) {   // not enough, or at/after the DMA position
            return false;
        }
        for (uint32_t i = 0; i < 5; i++) {
            header[i] = ring[(at + i) & mask];
        }
        uint16_t flen = frame_len_of(header);
        if (header_ok(header)) {
            if (flen > available) {
                return false;   // still arriving
            }
            *start = (at + flen) & mask;
            return true;
        }
    }
    return false;
}
