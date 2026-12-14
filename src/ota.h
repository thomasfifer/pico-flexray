#ifndef OTA_H
#define OTA_H

#include <stdint.h>
#include <stdbool.h>

// Over-the-air (CAN-FD) firmware update using the RP2350 bootrom's A/B partitions
// and TBYB ("try before you buy") rollback. See docs/canfd_protocol.md for the wire protocol.
//
// The caller (canfd_link.c) owns transport: each handler fills `reply` with an
// OTA_ACK payload and returns its length (0 = nothing to send).

#define OTA_SECTOR_SIZE     4096u
#define OTA_DATA_CHUNK_MAX  60u

// OTA_CTRL ops
#define OTA_OP_BEGIN        0x01
#define OTA_OP_COMMIT       0x02
#define OTA_OP_ABORT        0x03

// OTA_ACK kinds
#define OTA_ACK_BEGIN       0x01
#define OTA_ACK_COMMIT      0x02
#define OTA_ACK_ABORT       0x03
#define OTA_ACK_PROGRESS    0x04

// OTA_ACK status codes
#define OTA_OK              0
#define OTA_ERR_BAD_STATE   1
#define OTA_ERR_BAD_LENGTH  2
#define OTA_ERR_HW_MISMATCH 3
#define OTA_ERR_TOO_LARGE   4
#define OTA_ERR_NO_PARTITION 5
#define OTA_ERR_FLASH       6
#define OTA_ERR_VERIFY      7
#define OTA_ERR_HASH        8
#define OTA_ERR_OUT_OF_ORDER 9
#define OTA_ERR_TIMEOUT     10
#define OTA_ERR_BUSY        11

// Call once at boot, before any flash-touching work and before the relay
// decision. Reads boot info and the persisted settings record, and detects a
// rolled-back update.
void ota_boot_init(void);

// True while running an unconfirmed (TBYB) image that hasn't been bought yet.
bool ota_buy_pending(void);
// True if the previous OTA attempt rolled back to this (older) image.
bool ota_last_update_reverted(void);
// Partition this image booted from (-1 if no partition table).
int ota_boot_partition(void);
// True while an OTA session is open (forwarding is paused meanwhile).
bool ota_session_active(void);

uint8_t ota_handle_ctrl(const uint8_t *data, uint8_t len, uint8_t *reply);
uint8_t ota_handle_data(const uint8_t *data, uint8_t len, uint8_t *reply);

// Periodic work: session timeout, and buying a pending TBYB image once the
// conditions hold (self-check OK, enough uptime and, after a CAN OTA, contact
// from the comma). Returns a reply length if a timeout abort must be reported.
uint8_t ota_task(bool self_check_ok, bool host_seen_since_boot, uint8_t *reply);

// Set after a successful COMMIT has been acknowledged: main loop should reboot
// into the new image once the ack is on the wire.
bool ota_reboot_requested(void);
void ota_do_reboot(void);

#endif // OTA_H
