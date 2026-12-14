#ifndef TCAN4550_H
#define TCAN4550_H

#include <stdint.h>
#include <stdbool.h>

// Minimal TI TCAN4550 driver for the harness box's comma link

// Data-phase bit rates. The nominal (arbitration) rate is always 500 kbit/s
typedef enum {
    TCAN_DATA_RATE_2M = 0,  // panda's default; what the box boots at
    TCAN_DATA_RATE_5M = 1,
    TCAN_DATA_RATE_COUNT
} tcan_data_rate_t;

typedef struct {
    uint32_t id;
    bool extended;
    bool fd;
    bool brs;
    uint8_t len;        // decoded byte length (0..64)
    uint8_t data[64];
} tcan_frame_t;

typedef struct {
    bool initialized;
    bool self_test_ok;
    uint32_t device_id0;        // reads "TCAN" (0x4E414354) on a healthy part
    uint32_t device_id1;
    uint8_t tec;
    uint8_t rec;
    bool error_passive;
    bool bus_off;
    uint8_t last_error_code;    // PSR.LEC
    uint8_t last_data_error_code; // PSR.DLEC
    uint32_t bus_off_count;
    uint32_t init_recoveries;   // stale CCCR.INIT cleared (config request that completed late)
    uint32_t spi_error_count;   // global-status SPIERR seen on a transaction
    uint32_t rx_count;
    uint32_t rx_lost_count;     // RF0L/RF1L: message lost because an RX FIFO was full
    uint32_t tx_count;          // frames handed to the M_CAN for transmission
    tcan_data_rate_t data_rate;
    bool auto_retransmit;       // !CCCR.DAR
} tcan_status_t;

// Reset the chip, verify it answers over SPI, configure message RAM, filters and
// bit timing, and go on-bus in normal mode at TCAN_DATA_RATE_2M with automatic
// retransmission disabled.
// Returns false (and leaves self_test_ok false) if any step fails.
bool tcan_init(void);

// True once tcan_init() has succeeded.
bool tcan_ready(void);

// Reconfigure bit timing (briefly takes the controller off-bus via CCCR.INIT,
// which also drops any pending transmissions).
bool tcan_set_data_rate(tcan_data_rate_t rate);

// Enable/disable automatic retransmission (CCCR.DAR). Same off-bus caveat as above;
// a no-op if already in the requested state.
bool tcan_set_auto_retransmit(bool enabled);

// Queue a frame. use_priority_buffer selects the single dedicated TX buffer
// (heartbeat / control replies) instead of the TX FIFO (forwarded FlexRay traffic),
// so control traffic never waits behind a full forwarding queue. Returns false if
// the selected buffer/FIFO is full or the controller is not running.
bool tcan_send(bool use_priority_buffer, uint32_t id, bool extended, bool fd, bool brs,
               const uint8_t *data, uint8_t len);

// True if the dedicated priority TX buffer is free (no pending request).
bool tcan_priority_buffer_free(void);

// Free elements remaining in the TX FIFO.
uint8_t tcan_tx_fifo_free(void);

// Pop one received frame. FIFO0 holds standard-ID frames (mirrored FlexRay payload
// submissions), FIFO1 holds extended-ID frames in the control block
// 0x1FFFF000-0x1FFFF0FF; everything else is rejected by the acceptance filters.
// Returns false if both FIFOs are empty.
bool tcan_receive(tcan_frame_t *out);

// Poll status registers, recover from bus-off (by leaving INIT, which starts the
// standard 128x11-recessive-bit recovery), clear interrupt flags. Call regularly.
// Returns true if a bus-off condition was observed since the previous call.
bool tcan_service(void);

void tcan_get_status(tcan_status_t *out);

// Live M_CAN protocol status, TX pending bits and TX FIFO status, for the console status line.
void tcan_get_link_regs(uint32_t *psr, uint32_t *txbrp, uint32_t *txfqs);

// Round a byte length up to the nearest valid CAN-FD length, and convert.
uint8_t tcan_len_to_dlc(uint8_t len);
uint8_t tcan_dlc_to_len(uint8_t dlc);

#endif // TCAN4550_H
