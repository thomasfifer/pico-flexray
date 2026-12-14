#ifndef BOX_STATE_H
#define BOX_STATE_H

#include <stdint.h>
#include <stdbool.h>

// Relay / transceiver / fault state machine
//
//   power-on reset + self-check OK  -> MITM (relay split, box relays, injector OFF)
//   other reset / failed self-check -> BYPASS until the bus is quiet, then MITM
//   fault while in MITM, bus awake  -> BYPASS for the rest of that drive; re-arms
//                                      (back to MITM) once both FlexRay sides have
//                                      been quiet for REARM_QUIET_MS (car asleep)
//   MAX_FAULTED_DRIVES drives in a row ending in a fault -> BYPASS until power-on reset
//
// The self-check covers the box itself (TCAN, core1, forwarder). ERRN only counts
// while FlexRay traffic is present, so booting with the car asleep (the normal
// case) and the bus falling asleep after a drive are not faults.
//
// In BYPASS the bus halves are bridged by the relay's NC contacts, so the box
// must not transmit (it would echo every frame back onto the same bus): both
// TJA1082 transmitters are disabled (TXEN forced inactive, BGE low) while the
// receivers keep listening so traffic can still be forwarded to the comma.

typedef enum {
    BYPASS_REASON_NONE = 0,  // in MITM
    BYPASS_REASON_BOOTING = 1,
    BYPASS_REASON_NON_POWER_ON_RESET = 2,
    BYPASS_REASON_SELF_CHECK_FAILED = 3,
    BYPASS_REASON_FAULT_ERRN_FR1 = 4,
    BYPASS_REASON_FAULT_ERRN_FR2 = 5,
    BYPASS_REASON_FAULT_CORE1_STALL = 6,
    BYPASS_REASON_COMMANDED = 7,
    BYPASS_REASON_OTA = 8,
    BYPASS_REASON_FAULT_SIDE_SILENT = 9,  // one FlexRay side went silent while the other stayed active
} bypass_reason_t;

// Self-check failure bits (box_self_check()).
#define SELF_CHECK_TCAN       (1u << 0)
#define SELF_CHECK_ERRN_FR1   (1u << 1)
#define SELF_CHECK_ERRN_FR2   (1u << 2)
#define SELF_CHECK_CORE1      (1u << 3)
#define SELF_CHECK_FORWARDER  (1u << 4)

// Incremented continuously by core1's main loop; core0 watches it for stalls.
extern volatile uint32_t core1_alive_counter;

// Very first thing in main(): put every board output in its safe state
// (relay de-energized, transmitters disabled, TCAN held out of reset-glitch).
void box_early_init(void);

// Capture the reset reason (call once, early). Returns true if this boot was a
// normal power-on (POR/brown-out), the only case allowed to enter MITM on its own.
bool box_capture_reset_reason(void);
uint32_t box_reset_reason_raw(void);   // POWMAN CHIP_RESET register snapshot
bool box_was_power_on_reset(void);

// Re-apply "transmitters off". pio_gpio_init() (used by the PIO streamer and
// forwarder setup) may rewrite a pad's CTRL register, dropping the TXEN output
// override, so call this after all PIO setup and before box_transceivers_on().
void box_force_tx_off(void);

// Bring the transceivers out of standby (receivers on, transmitters still off).
void box_transceivers_on(void);

// Mark the PIO forwarder as loaded (part of the self-check).
void box_set_forwarder_ready(void);

// Returns 0 if healthy, else SELF_CHECK_* bits.
uint32_t box_self_check(void);

// Called once after boot setup: goes to MITM if this was a power-on reset and the
// self-check passes, otherwise latches bypass with the reason. Returns the result.
bool box_boot_decide(void);

// ENTER_MITM: runs the self-check; on success splits the bus and clears any latch.
// Returns 0 on success, else SELF_CHECK_* bits (and stays in bypass).
uint32_t box_enter_mitm(void);

// Enter (latched) bypass with the given reason. Disables the injector.
void box_enter_bypass(bypass_reason_t reason);

// Fault monitor, per-drive latch / re-arm and status LED. Call every main-loop iteration.
void box_task(void);

// Called for every received FlexRay frame (FR2 = vehicle side, FR1 = ECU side).
void box_note_fr_activity(bool from_vehicle, bool from_ecu);
bool box_fr_veh_active(void);
bool box_fr_ecu_active(void);

bool box_is_mitm(void);
bypass_reason_t box_bypass_reason(void);
bool box_errn_fr1_ok(void);
bool box_errn_fr2_ok(void);
uint32_t box_last_self_check(void);

#endif // BOX_STATE_H
