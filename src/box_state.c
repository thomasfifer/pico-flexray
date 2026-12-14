#include "box_state.h"

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/structs/powman.h"
#include "board.h"
#include "tcan4550.h"
#include "flexray_forwarder_with_injector.h"

// How long an ERRN line must stay asserted (low) while in MITM, with FlexRay
// traffic present, before it is treated as a transceiver fault.
#ifndef ERRN_FAULT_MS
#define ERRN_FAULT_MS 500
#endif
// Core1 must advance core1_alive_counter at least this often.
#ifndef CORE1_STALL_MS
#define CORE1_STALL_MS 100
#endif
// A side counts as active if a frame arrived from it this recently. FlexRay
// frames arrive every 5 ms cycle, so this only has to ride over brief gaps.
#ifndef FR_ACTIVE_MS
#define FR_ACTIVE_MS 100
#endif
// In MITM, once both sides have been active this drive, one side silent this long
// while the other is still active is a fault (a dead transceiver, relay contact or
// forwarding path). FlexRay sleep stops both sides together.
#ifndef SIDE_SILENT_FAULT_MS
#define SIDE_SILENT_FAULT_MS 1000
#endif
// In MITM, a side that never joins while the other is active is a fault too (the
// ECU can't sync if the box isn't bridging). Generous, to cover FlexRay startup.
#ifndef SIDE_JOIN_TIMEOUT_MS
#define SIDE_JOIN_TIMEOUT_MS 5000
#endif
// Both sides silent this long = the car is asleep: the drive is over and a latched
// bypass re-arms (back to MITM while the bus is quiet, so the relays never switch
// under traffic).
#ifndef REARM_QUIET_MS
#define REARM_QUIET_MS 10000
#endif
// After this many consecutive drives ending in a fault, stay in bypass until the
// next power-on reset instead of re-arming.
#ifndef MAX_FAULTED_DRIVES
#define MAX_FAULTED_DRIVES 3
#endif
// Relay operate time is a few ms; wait comfortably longer before transmitting.
#define RELAY_SETTLE_MS 20

volatile uint32_t core1_alive_counter = 0;

static uint32_t reset_reason_raw;
static bool power_on_reset;
static bool forwarder_ready;
static bool mitm;
static bypass_reason_t bypass_reason = BYPASS_REASON_BOOTING;
static uint32_t last_self_check;

static bool errn1_low_tracking, errn2_low_tracking;
static absolute_time_t errn1_low_since, errn2_low_since;
static uint32_t core1_last_seen;
static absolute_time_t core1_last_change;

// FlexRay activity, fed by box_note_fr_activity() for every received frame.
static absolute_time_t last_fr_veh, last_fr_ecu, boot_time;
static bool fr_veh_ever, fr_ecu_ever;

// Per-drive latch. A "drive" starts with the first traffic and ends once both
// sides have been quiet for REARM_QUIET_MS.
static bool drive_active;         // traffic seen since the last quiet period
static bool drive_faulted;        // a fault latched bypass during this drive
static bool drive_both_sides;     // both sides active together since entering MITM
static bool one_sided;            // exactly one side active (MITM)
static absolute_time_t one_sided_since;
static absolute_time_t next_rearm_try;
static uint32_t faulted_drives;   // consecutive drives that ended in a fault
static bool rearm_blocked;        // too many faulted drives: wait for a power-on reset

static void tx_enable(bool enable)
{
    if (enable) {
        gpio_put(BGE_PIN, 1);
        gpio_set_outover(TXEN_FR_1_PIN, GPIO_OVERRIDE_NORMAL);
        gpio_set_outover(TXEN_FR_2_PIN, GPIO_OVERRIDE_NORMAL);
    } else {
        gpio_set_outover(TXEN_FR_1_PIN, GPIO_OVERRIDE_HIGH);
        gpio_set_outover(TXEN_FR_2_PIN, GPIO_OVERRIDE_HIGH);
        gpio_put(BGE_PIN, 0);
    }
}

void box_early_init(void)
{
    // Relay de-energized = bypass
    gpio_init(RELAY_GATE_PIN);
    gpio_put(RELAY_GATE_PIN, 0);
    gpio_set_dir(RELAY_GATE_PIN, GPIO_OUT);

    // TCAN4550 RST has no external pull: hold it inactive.
    gpio_init(TCAN_RST_PIN);
    gpio_put(TCAN_RST_PIN, 0);
    gpio_set_dir(TCAN_RST_PIN, GPIO_OUT);

    // Transceivers in standby, transmitters blocked.
    gpio_init(BGE_PIN);
    gpio_put(BGE_PIN, 0);
    gpio_set_dir(BGE_PIN, GPIO_OUT);
    gpio_init(STBN_PIN);
    gpio_put(STBN_PIN, 0);
    gpio_set_dir(STBN_PIN, GPIO_OUT);

    gpio_pull_up(TXEN_FR_1_PIN);
    gpio_pull_up(TXEN_FR_2_PIN);
    gpio_set_outover(TXEN_FR_1_PIN, GPIO_OVERRIDE_HIGH);
    gpio_set_outover(TXEN_FR_2_PIN, GPIO_OVERRIDE_HIGH);

    gpio_init(RXD_FR_1_PIN);
    gpio_set_dir(RXD_FR_1_PIN, GPIO_IN);
    gpio_pull_up(RXD_FR_1_PIN);
    gpio_init(RXD_FR_2_PIN);
    gpio_set_dir(RXD_FR_2_PIN, GPIO_IN);
    gpio_pull_up(RXD_FR_2_PIN);

    gpio_init(ERRN_FR_1_PIN);
    gpio_set_dir(ERRN_FR_1_PIN, GPIO_IN);
    gpio_pull_up(ERRN_FR_1_PIN);
    gpio_init(ERRN_FR_2_PIN);
    gpio_set_dir(ERRN_FR_2_PIN, GPIO_IN);
    gpio_pull_up(ERRN_FR_2_PIN);

    gpio_init(STATUS_LED_PIN);
    gpio_set_dir(STATUS_LED_PIN, GPIO_OUT);
}

bool box_capture_reset_reason(void)
{
    reset_reason_raw = powman_hw->chip_reset;
    power_on_reset = (reset_reason_raw & (POWMAN_CHIP_RESET_HAD_POR_BITS | POWMAN_CHIP_RESET_HAD_BOR_BITS)) != 0;
    return power_on_reset;
}

uint32_t box_reset_reason_raw(void) { return reset_reason_raw; }
bool box_was_power_on_reset(void) { return power_on_reset; }

void box_force_tx_off(void)
{
    tx_enable(false);
}

void box_transceivers_on(void)
{
    gpio_put(STBN_PIN, 1);
}

void box_set_forwarder_ready(void)
{
    forwarder_ready = true;
}

bool box_errn_fr1_ok(void) { return gpio_get(ERRN_FR_1_PIN) != 0; }
bool box_errn_fr2_ok(void) { return gpio_get(ERRN_FR_2_PIN) != 0; }

static uint32_t ms_since(absolute_time_t t)
{
    int64_t us = absolute_time_diff_us(t, get_absolute_time());
    return us <= 0 ? 0u : (uint32_t)(us / 1000);
}

static bool side_active(bool ever, absolute_time_t last)
{
    return ever && ms_since(last) < FR_ACTIVE_MS;
}

bool box_fr_veh_active(void) { return side_active(fr_veh_ever, last_fr_veh); }
bool box_fr_ecu_active(void) { return side_active(fr_ecu_ever, last_fr_ecu); }
static bool bus_active(void) { return box_fr_veh_active() || box_fr_ecu_active(); }

// Time since the last frame from either side (or since boot if none yet).
static uint32_t quiet_ms(void)
{
    uint32_t q = ms_since(boot_time);
    if (fr_veh_ever && ms_since(last_fr_veh) < q) q = ms_since(last_fr_veh);
    if (fr_ecu_ever && ms_since(last_fr_ecu) < q) q = ms_since(last_fr_ecu);
    return q;
}

void box_note_fr_activity(bool from_vehicle, bool from_ecu)
{
    absolute_time_t now = get_absolute_time();
    if (from_vehicle) { last_fr_veh = now; fr_veh_ever = true; }
    if (from_ecu) { last_fr_ecu = now; fr_ecu_ever = true; }
    drive_active = true;
}

uint32_t box_self_check(void)
{
    uint32_t fail = 0;
    if (!tcan_ready()) fail |= SELF_CHECK_TCAN;
    if (bus_active()) {
        if (!box_errn_fr1_ok()) fail |= SELF_CHECK_ERRN_FR1;
        if (!box_errn_fr2_ok()) fail |= SELF_CHECK_ERRN_FR2;
    }
    if (!forwarder_ready) fail |= SELF_CHECK_FORWARDER;

    // Core1 must be making progress right now.
    uint32_t c0 = core1_alive_counter;
    sleep_ms(2);
    if (core1_alive_counter == c0) fail |= SELF_CHECK_CORE1;

    last_self_check = fail;
    return fail;
}

uint32_t box_last_self_check(void) { return last_self_check; }

static void go_mitm(void)
{
    tx_enable(false);
    gpio_put(RELAY_GATE_PIN, 1);
    sleep_ms(RELAY_SETTLE_MS);
    tx_enable(true);
    mitm = true;
    bypass_reason = BYPASS_REASON_NONE;
    drive_both_sides = false;
    one_sided = false;
    errn1_low_tracking = errn2_low_tracking = false;
    core1_last_seen = core1_alive_counter;
    core1_last_change = get_absolute_time();
    printf("Relay: MITM (pure relay, injector %s)\n", injector_is_enabled() ? "ON" : "off");
}

void box_enter_bypass(bypass_reason_t reason)
{
    // Order matters: stop transmitting before the halves are bridged.
    injector_set_enabled(false);
    tx_enable(false);
    gpio_put(RELAY_GATE_PIN, 0);
    if (mitm || bypass_reason != reason) {
        printf("Relay: BYPASS (reason %d)\n", (int)reason);
    }
    mitm = false;
    bypass_reason = reason;
}

// A fault during a drive: bypass for the rest of it (box_task re-arms once the car sleeps).
static void fault(bypass_reason_t reason)
{
    if (!drive_faulted) {
        drive_faulted = true;
        faulted_drives++;
    }
    box_enter_bypass(reason);
}

bool box_boot_decide(void)
{
    boot_time = get_absolute_time();
    uint32_t check = box_self_check();
    printf("Boot: reset_reason=0x%08lx power_on=%d self_check=0x%02lx ERRN1=%d ERRN2=%d\n",
           (unsigned long)reset_reason_raw, power_on_reset, (unsigned long)check,
           box_errn_fr1_ok(), box_errn_fr2_ok());
    if (!power_on_reset) {
        // Possibly a crash mid-drive: stay out of the way until the bus has been
        // quiet for REARM_QUIET_MS (about that long after boot if the car is asleep).
        box_enter_bypass(BYPASS_REASON_NON_POWER_ON_RESET);
        return false;
    }
    if (check != 0) {
        box_enter_bypass(BYPASS_REASON_SELF_CHECK_FAILED);
        return false;
    }
    go_mitm();
    return true;
}

uint32_t box_enter_mitm(void)
{
    if (mitm) {
        return 0;
    }
    uint32_t check = box_self_check();
    if (check != 0) {
        printf("ENTER_MITM refused: self_check=0x%02lx\n", (unsigned long)check);
        return check;
    }
    go_mitm();
    return 0;
}

static void update_led(void)
{
    // MITM: 1 Hz blink. Bypass waiting for the comma: 4 Hz. Booting: solid.
    uint32_t ms = to_ms_since_boot(get_absolute_time());
    bool on;
    if (mitm) {
        on = (ms / 500) & 1;
    } else if (bypass_reason == BYPASS_REASON_BOOTING) {
        on = true;
    } else {
        on = (ms / 125) & 1;
    }
    gpio_put(STATUS_LED_PIN, on);
}

// Ends the drive once the bus has been quiet long enough; returns true while quiet.
static bool track_drive_end(void)
{
    if (quiet_ms() < REARM_QUIET_MS) {
        return false;
    }
    if (drive_active) {
        if (!drive_faulted) {
            faulted_drives = 0;   // a clean drive breaks the streak
        }
        drive_active = false;
        drive_faulted = false;
    }
    return true;
}

static void try_rearm(void)
{
    // Commanded and OTA bypass are explicit operator actions: never undone here.
    if (bypass_reason == BYPASS_REASON_COMMANDED || bypass_reason == BYPASS_REASON_OTA ||
        bypass_reason == BYPASS_REASON_BOOTING || rearm_blocked || !time_reached(next_rearm_try)) {
        return;
    }
    next_rearm_try = make_timeout_time_ms(1000);
    if (faulted_drives >= MAX_FAULTED_DRIVES) {
        rearm_blocked = true;
        printf("Relay: %lu faulted drives in a row, staying in bypass until a power-on reset\n",
               (unsigned long)faulted_drives);
        return;
    }
    uint32_t check = box_self_check();
    if (check != 0) {
        if (bypass_reason != BYPASS_REASON_SELF_CHECK_FAILED) {
            printf("Relay: re-arm refused: self_check=0x%02lx\n", (unsigned long)check);
        }
        bypass_reason = BYPASS_REASON_SELF_CHECK_FAILED;
        return;
    }
    printf("Relay: bus quiet for %u ms, re-arming\n", (unsigned)REARM_QUIET_MS);
    go_mitm();
}

static bool errn_fault(bool ok, bool *tracking, absolute_time_t *since, absolute_time_t now)
{
    if (ok || !bus_active()) {
        *tracking = false;
        return false;
    }
    if (!*tracking) {
        *tracking = true;
        *since = now;
        return false;
    }
    return absolute_time_diff_us(*since, now) > (int64_t)ERRN_FAULT_MS * 1000;
}

void box_task(void)
{
    update_led();
    bool quiet = track_drive_end();
    if (!mitm) {
        if (quiet) {
            try_rearm();
        }
        return;
    }
    absolute_time_t now = get_absolute_time();

    // Transceiver error lines, only while the bus is awake.
    if (errn_fault(box_errn_fr1_ok(), &errn1_low_tracking, &errn1_low_since, now)) {
        fault(BYPASS_REASON_FAULT_ERRN_FR1);
        return;
    }
    if (errn_fault(box_errn_fr2_ok(), &errn2_low_tracking, &errn2_low_since, now)) {
        fault(BYPASS_REASON_FAULT_ERRN_FR2);
        return;
    }

    // One side silent (or never joining) while the other keeps talking. Both
    // quiet together is the bus going to sleep, not a failure.
    bool veh = box_fr_veh_active(), ecu = box_fr_ecu_active();
    if (veh != ecu) {
        if (!one_sided) {
            one_sided = true;
            one_sided_since = now;
        }
        uint32_t limit = drive_both_sides ? SIDE_SILENT_FAULT_MS : SIDE_JOIN_TIMEOUT_MS;
        if (ms_since(one_sided_since) > limit) {
            printf("Relay: %s side %s for %lu ms while the other is active\n", veh ? "ECU" : "vehicle",
                   drive_both_sides ? "silent" : "never joined", (unsigned long)limit);
            fault(BYPASS_REASON_FAULT_SIDE_SILENT);
            return;
        }
    } else {
        one_sided = false;
        drive_both_sides = veh;   // both active, or both quiet (asleep)
    }

    // Core1 (PIO IRQs + injection poll) liveness.
    uint32_t c = core1_alive_counter;
    if (c != core1_last_seen) {
        core1_last_seen = c;
        core1_last_change = now;
    } else if (absolute_time_diff_us(core1_last_change, now) > (int64_t)CORE1_STALL_MS * 1000) {
        fault(BYPASS_REASON_FAULT_CORE1_STALL);
    }
}

bool box_is_mitm(void) { return mitm; }
bypass_reason_t box_bypass_reason(void) { return bypass_reason; }
