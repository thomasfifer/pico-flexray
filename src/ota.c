#include "ota.h"

#include <stdio.h>
#include <string.h>
#include <stddef.h>
#include "pico/stdlib.h"
#include "pico/bootrom.h"
#include "pico/flash.h"
#include "hardware/flash.h"
#include "pico/sha256.h"
#include "boot/bootrom_constants.h"
#include "boot/picoboot_constants.h"
#include "boot/picobin.h"
#include "boot/uf2.h"
#include "hardware/regs/addressmap.h"
#include "board.h"
#include "box_state.h"
#include "fw_version.h"
#include "log_stream.h"

// ---------------------------------------------------------------------------
// Persisted settings record. Lives in the last 4 KiB sector of a 2 MiB flash,
// which the partition table (partition_table.json) leaves unpartitioned. Only
// used to carry "an OTA just happened" across the update reboot.
// ---------------------------------------------------------------------------
#ifndef SETTINGS_FLASH_OFFSET
#define SETTINGS_FLASH_OFFSET (0x200000u - 0x1000u)
#endif
#define SETTINGS_MAGIC 0x58425246u   // "FRBX"

typedef struct {
    uint32_t magic;
    uint8_t layout;          // 1
    uint8_t ota_pending;     // an OTA reboot into a new image is in progress
    uint8_t require_host;    // new image must hear from the comma before buying
    uint8_t tgt_major, tgt_minor, tgt_patch;
    uint8_t reserved[2];
    uint32_t checksum;
} settings_t;

// Time after boot before a pending image may be bought, and the window the
// comma has to show up in after a CAN OTA. The bootrom's TBYB watchdog
// (~16.7 s) reverts the update if we never buy.
#define BUY_MIN_UPTIME_MS 3000u
#define SESSION_TIMEOUT_MS 2000u

static uint8_t workarea[4096] __attribute__((aligned(4)));
static uint8_t sector_buf[OTA_SECTOR_SIZE] __attribute__((aligned(4)));

static boot_info_t boot_info;
static bool buy_pending;
static bool reverted;
static settings_t settings;
static bool settings_valid;

static struct {
    bool active;
    uint32_t image_size;
    uint8_t expected_sha[32];
    uint8_t ver[3];
    uint32_t part_offset;    // physical flash offset of the target partition
    uint32_t part_size;
    uint32_t next_offset;    // next image byte we expect
    uint32_t sector_fill;    // bytes in sector_buf
    pico_sha256_state_t sha;
    bool sha_started;
    absolute_time_t last_activity;
} s;

static bool reboot_requested;
static uint32_t reboot_addr;

// ---------------------------------------------------------------------------
// Flash helpers. All offsets are physical flash offsets.
//
// Erase/program use the SDK's flash_range_*(), which work on physical offsets
// (no A/B address translation) and restore XIP afterwards. Reads go through the
// untranslated, uncached XIP alias, so they see physical flash regardless of
// which partition we booted from.
//
// Every erase/program runs inside flash_safe_execute(), so core1 is parked and
// IRQs are off while XIP is unavailable. Only ever called while the relay is in
// bypass.
//
// NEVER nest flash_safe_execute(). It saves the caller's interrupt state in one
// static slot per core, so a nested call overwrites "enabled" with "disabled"
// and the outer exit leaves core0's interrupts off for good: the main loop
// keeps running but USB (and every other IRQ) is dead. The SDK's bootrom
// wrappers rom_flash_op() and rom_explicit_buy() already call
// flash_safe_execute() themselves, so they must only be called directly.
// ---------------------------------------------------------------------------
enum { FLASH_JOB_ERASE, FLASH_JOB_PROGRAM };

typedef struct {
    int op;
    uint32_t offset;
    uint32_t size;
    const uint8_t *buf;
} flash_job_t;

static void flash_job(void *param)
{
    flash_job_t *j = (flash_job_t *)param;
    if (j->op == FLASH_JOB_ERASE) {
        flash_range_erase(j->offset, j->size);
    } else {
        flash_range_program(j->offset, j->buf, j->size);
    }
}

static int flash_run(int op, uint32_t offset, uint32_t size, const uint8_t *buf)
{
    flash_job_t j = {.op = op, .offset = offset, .size = size, .buf = buf};
    return flash_safe_execute(flash_job, &j, 1000) == PICO_OK ? 0 : -1;
}

static inline const uint8_t *flash_phys_ptr(uint32_t offset)
{
    return (const uint8_t *)(XIP_NOCACHE_NOALLOC_NOTRANSLATE_BASE + offset);
}

static uint32_t settings_checksum(const settings_t *st)
{
    const uint8_t *p = (const uint8_t *)st;
    uint32_t sum = 0x12345678u;
    for (size_t i = 0; i < offsetof(settings_t, checksum); i++) {
        sum = (sum << 5) + sum + p[i];
    }
    return sum;
}

static void settings_load(void)
{
    memcpy(&settings, flash_phys_ptr(SETTINGS_FLASH_OFFSET), sizeof(settings));
    settings_valid = settings.magic == SETTINGS_MAGIC && settings.layout == 1 &&
                     settings.checksum == settings_checksum(&settings);
    if (!settings_valid) {
        memset(&settings, 0, sizeof(settings));
    }
}

static bool settings_store(const settings_t *st)
{
    uint8_t page[256] __attribute__((aligned(4)));
    memset(page, 0xFF, sizeof(page));
    settings_t tmp = *st;
    tmp.magic = SETTINGS_MAGIC;
    tmp.layout = 1;
    tmp.checksum = settings_checksum(&tmp);
    memcpy(page, &tmp, sizeof(tmp));
    if (flash_run(FLASH_JOB_ERASE, SETTINGS_FLASH_OFFSET, 4096, NULL) != 0) return false;
    if (flash_run(FLASH_JOB_PROGRAM, SETTINGS_FLASH_OFFSET, sizeof(page), page) != 0) return false;
    if (memcmp(flash_phys_ptr(SETTINGS_FLASH_OFFSET), page, sizeof(page)) != 0) return false;
    settings = tmp;
    settings_valid = true;
    return true;
}

static void settings_clear_ota(void)
{
    if (settings_valid && settings.ota_pending) {
        settings_t st = settings;
        st.ota_pending = 0;
        st.require_host = 0;
        (void)settings_store(&st);
    }
}

// ---------------------------------------------------------------------------
// Boot
// ---------------------------------------------------------------------------
void ota_boot_init(void)
{
    memset(&boot_info, 0, sizeof(boot_info));
    if (rom_get_boot_info(&boot_info)) {
        buy_pending = (boot_info.tbyb_and_update_info & BOOT_TBYB_AND_UPDATE_FLAG_BUY_PENDING) != 0;
    } else {
        boot_info.partition = -1;
    }
    settings_load();

    if (!buy_pending && settings_valid && settings.ota_pending) {
        // An update reboot happened, but we are not a pending image: either the
        // new image was bought and power dropped before it cleared the flag
        // (versions match), or TBYB rolled back to us.
        reverted = !(settings.tgt_major == FW_VERSION_MAJOR && settings.tgt_minor == FW_VERSION_MINOR &&
                     settings.tgt_patch == FW_VERSION_PATCH);
        settings_clear_ota();
    }
    printf("Boot: partition=%d boot_type=%u tbyb_info=0x%02x buy_pending=%d ota_reverted=%d\n",
           boot_info.partition, boot_info.boot_type, boot_info.tbyb_and_update_info, buy_pending, reverted);
}

bool ota_buy_pending(void) { return buy_pending; }
bool ota_last_update_reverted(void) { return reverted; }
int ota_boot_partition(void) { return boot_info.partition; }
bool ota_session_active(void) { return s.active; }

// ---------------------------------------------------------------------------
// Session
// ---------------------------------------------------------------------------
static uint8_t make_reply(uint8_t *reply, uint8_t kind, uint8_t status)
{
    reply[0] = kind;
    reply[1] = status;
    return 2;
}

static uint8_t put_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
    return 4;
}

static uint32_t get_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void session_end(void)
{
    if (s.sha_started) {
        sha256_result_t discard;
        pico_sha256_finish(&s.sha, &discard);
        s.sha_started = false;
    }
    s.active = false;
}

static uint8_t progress_reply(uint8_t *reply, uint8_t status)
{
    uint8_t n = make_reply(reply, OTA_ACK_PROGRESS, status);
    n += put_u32(reply + n, s.next_offset);
    return n;
}

// Locate the partition a new image should go to (the one we are not running from).
static bool find_target_partition(uint32_t *offset, uint32_t *size)
{
    if (boot_info.partition < 0) {
        return false;
    }
    rom_flash_flush_cache();
    if (rom_load_partition_table(workarea, sizeof(workarea), false) != 0) {
        return false;
    }
    resident_partition_t part;
    int rc = rom_get_uf2_target_partition(workarea, sizeof(workarea), RP2350_ARM_S_FAMILY_ID, &part);
    if (rc < 0 || rc == boot_info.partition) {
        return false;
    }
    uint32_t first = (part.permissions_and_location & PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_BITS) >>
                     PICOBIN_PARTITION_LOCATION_FIRST_SECTOR_LSB;
    uint32_t last = (part.permissions_and_location & PICOBIN_PARTITION_LOCATION_LAST_SECTOR_BITS) >>
                    PICOBIN_PARTITION_LOCATION_LAST_SECTOR_LSB;
    *offset = first * OTA_SECTOR_SIZE;
    *size = (last + 1 - first) * OTA_SECTOR_SIZE;
    return true;
}

static int flush_sector(void)
{
    if (s.sector_fill == 0) {
        return OTA_OK;
    }
    uint32_t image_off = s.next_offset - s.sector_fill;   // sector-aligned
    uint32_t flash_off = s.part_offset + image_off;

    pico_sha256_update_blocking(&s.sha, sector_buf, s.sector_fill);

    // Pad the tail of the last (partial) sector with erased-flash value.
    if (s.sector_fill < OTA_SECTOR_SIZE) {
        memset(sector_buf + s.sector_fill, 0xFF, OTA_SECTOR_SIZE - s.sector_fill);
    }
    if (flash_run(FLASH_JOB_ERASE, flash_off, OTA_SECTOR_SIZE, NULL) != 0) return OTA_ERR_FLASH;
    if (flash_run(FLASH_JOB_PROGRAM, flash_off, OTA_SECTOR_SIZE, sector_buf) != 0) return OTA_ERR_FLASH;
    if (memcmp(flash_phys_ptr(flash_off), sector_buf, OTA_SECTOR_SIZE) != 0) return OTA_ERR_VERIFY;
    s.sector_fill = 0;
    return OTA_OK;
}

static uint8_t handle_begin(const uint8_t *d, uint8_t len, uint8_t *reply)
{
    // [op][u32 size][32 sha256][u8 major][u8 minor][u8 patch][u8 hw_id]
    if (len < 1 + 4 + 32 + 4) {
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_BAD_LENGTH);
    }
    if (buy_pending) {
        // The other partition holds our only known-good fallback; don't touch it
        // until this image has been confirmed.
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_BUSY);
    }
    if (d[40] != BOARD_HW_ID) {
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_HW_MISMATCH);
    }
    if (s.active) {
        session_end();   // BEGIN while active restarts the session
    }

    uint32_t part_off, part_size;
    if (!find_target_partition(&part_off, &part_size)) {
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_NO_PARTITION);
    }
    uint32_t size = get_u32(d + 1);
    if (size == 0 || size > part_size) {
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_TOO_LARGE);
    }

    // Flash writes stall XIP on both cores: get the car off the box first.
    box_enter_bypass(BYPASS_REASON_OTA);

    memset(&s, 0, sizeof(s));
    if (pico_sha256_try_start(&s.sha, SHA256_BIG_ENDIAN, true) != PICO_OK) {
        return make_reply(reply, OTA_ACK_BEGIN, OTA_ERR_BUSY);
    }
    s.sha_started = true;
    s.active = true;
    s.image_size = size;
    memcpy(s.expected_sha, d + 5, 32);
    memcpy(s.ver, d + 37, 3);
    s.part_offset = part_off;
    s.part_size = part_size;
    s.last_activity = get_absolute_time();
    printf("OTA begin: %lu bytes -> partition @0x%06lx (%lu bytes), version %u.%u.%u\n",
           (unsigned long)size, (unsigned long)part_off, (unsigned long)part_size, s.ver[0], s.ver[1], s.ver[2]);

    uint8_t n = make_reply(reply, OTA_ACK_BEGIN, OTA_OK);
    n += put_u32(reply + n, part_off);
    n += put_u32(reply + n, part_size);
    reply[n++] = (uint8_t)(OTA_SECTOR_SIZE & 0xFF);
    reply[n++] = (uint8_t)(OTA_SECTOR_SIZE >> 8);
    reply[n++] = OTA_DATA_CHUNK_MAX;
    return n;
}

static uint8_t handle_commit(uint8_t *reply)
{
    if (!s.active) {
        return make_reply(reply, OTA_ACK_COMMIT, OTA_ERR_BAD_STATE);
    }
    s.last_activity = get_absolute_time();
    if (s.next_offset != s.image_size) {
        return make_reply(reply, OTA_ACK_COMMIT, OTA_ERR_BAD_LENGTH);
    }
    int rc = flush_sector();
    if (rc != OTA_OK) {
        session_end();
        return make_reply(reply, OTA_ACK_COMMIT, (uint8_t)rc);
    }
    sha256_result_t result;
    pico_sha256_finish(&s.sha, &result);
    s.sha_started = false;
    if (memcmp(result.bytes, s.expected_sha, 32) != 0) {
        printf("OTA commit: SHA-256 mismatch\n");
        session_end();
        return make_reply(reply, OTA_ACK_COMMIT, OTA_ERR_HASH);
    }

    settings_t st = settings;
    st.ota_pending = 1;
    st.require_host = 1;
    st.tgt_major = s.ver[0];
    st.tgt_minor = s.ver[1];
    st.tgt_patch = s.ver[2];
    if (!settings_store(&st)) {
        session_end();
        return make_reply(reply, OTA_ACK_COMMIT, OTA_ERR_FLASH);
    }

    printf("OTA commit OK, rebooting into partition @0x%06lx\n", (unsigned long)s.part_offset);
    reboot_addr = XIP_BASE + s.part_offset;
    reboot_requested = true;
    s.active = false;
    return make_reply(reply, OTA_ACK_COMMIT, OTA_OK);
}

uint8_t ota_handle_ctrl(const uint8_t *data, uint8_t len, uint8_t *reply)
{
    if (len < 1) {
        return 0;
    }
    switch (data[0]) {
    case OTA_OP_BEGIN:
        return handle_begin(data, len, reply);
    case OTA_OP_COMMIT:
        return handle_commit(reply);
    case OTA_OP_ABORT:
        if (s.active) {
            session_end();
            printf("OTA aborted by host\n");
        }
        return make_reply(reply, OTA_ACK_ABORT, OTA_OK);
    default:
        return 0;
    }
}

uint8_t ota_handle_data(const uint8_t *data, uint8_t len, uint8_t *reply)
{
    if (!s.active || len < 5) {
        return 0;
    }
    s.last_activity = get_absolute_time();
    uint32_t offset = get_u32(data);
    uint32_t n = (uint32_t)(len - 4);
    const uint8_t *chunk = data + 4;

    if (offset != s.next_offset) {
        if (offset < s.next_offset) {
            return 0;   // duplicate (retransmitted window); ignore quietly
        }
        return progress_reply(reply, OTA_ERR_OUT_OF_ORDER);
    }
    if (offset + n > s.image_size) {
        n = s.image_size - offset;   // CAN-FD DLC padding past the end of the image
    }
    // Never let a chunk straddle a sector boundary: the host sends one sector at
    // a time, in chunks that divide it, but clamp defensively.
    uint32_t room = OTA_SECTOR_SIZE - s.sector_fill;
    if (n > room) {
        n = room;
    }
    memcpy(sector_buf + s.sector_fill, chunk, n);
    s.sector_fill += n;
    s.next_offset += n;

    if (s.sector_fill == OTA_SECTOR_SIZE) {
        int rc = flush_sector();
        if (rc != OTA_OK) {
            uint8_t r = progress_reply(reply, (uint8_t)rc);
            session_end();
            return r;
        }
        LOG_VERBOSE("OTA sector @0x%06lx written\n", (unsigned long)(s.next_offset - OTA_SECTOR_SIZE));
        return progress_reply(reply, OTA_OK);
    }
    if (s.next_offset == s.image_size) {
        // Final partial sector: acknowledge receipt; it is written at COMMIT.
        return progress_reply(reply, OTA_OK);
    }
    return 0;
}

uint8_t ota_task(bool self_check_ok, bool host_seen_since_boot, uint8_t *reply)
{
    if (s.active && absolute_time_diff_us(s.last_activity, get_absolute_time()) >
                        (int64_t)SESSION_TIMEOUT_MS * 1000) {
        printf("OTA session timed out\n");
        session_end();
        return make_reply(reply, OTA_ACK_ABORT, OTA_ERR_TIMEOUT);
    }

    if (buy_pending && self_check_ok && to_ms_since_boot(get_absolute_time()) >= BUY_MIN_UPTIME_MS) {
        bool need_host = settings_valid && settings.ota_pending && settings.require_host;
        if (!need_host || host_seen_since_boot) {
            // rom_explicit_buy() runs itself under flash_safe_execute(): do not wrap it again
            int rc = rom_explicit_buy(workarea, sizeof(workarea));
            printf("TBYB: explicit buy -> %d\n", rc);
            if (rc == 0) {
                buy_pending = false;
                settings_clear_ota();
            }
        }
    }
    return 0;
}

bool ota_reboot_requested(void) { return reboot_requested; }

void ota_do_reboot(void)
{
    rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_FLASH_UPDATE | REBOOT2_FLAG_NO_RETURN_ON_SUCCESS, 10, reboot_addr, 0);
    while (true) {
        tight_loop_contents();
    }
}
