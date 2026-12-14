#include "panda_usb.h"
#include "pico/stdlib.h"
#include "pico/unique_id.h"
#include "pico/bootrom.h"
#include "hardware/watchdog.h"
#include "tusb.h"
#include "flexray_frame.h"
#include "flexray_fifo.h"
#include "flexray_forwarder_with_injector.h"
#include "canfd_link.h"
#include "canfd_protocol.h"
#include <string.h>

// Add near top after includes
static absolute_time_t last_usb_activity = 0;

// Bitmask-to-decimal: each set bit contributes its channel number as a digit.
// Index is the 4-bit source bitmask (FR1=bit3, FR2=bit2, FR3=bit1, FR4=bit0).
static const uint8_t source_decimal[16] = {
    0,    // 0b0000  unknown
    4,    // 0b0001  FR4
    3,    // 0b0010  FR3
    34,   // 0b0011  FR3+FR4
    2,    // 0b0100  FR2
    24,   // 0b0101  FR2+FR4
    23,   // 0b0110  FR2+FR3
    234,  // 0b0111  FR2+FR3+FR4
    1,    // 0b1000  FR1
    14,   // 0b1001  FR1+FR4
    13,   // 0b1010  FR1+FR3
    134,  // 0b1011  FR1+FR3+FR4
    12,   // 0b1100  FR1+FR2
    124,  // 0b1101  FR1+FR2+FR4
    123,  // 0b1110  FR1+FR2+FR3
    0,    // 0b1111  all (overflow, should not happen)
};

// FlexRay FIFO
static flexray_fifo_t flexray_fifo;

// For delayed reset/bootloader
static bool pending_reset = false;
static bool pending_bootloader = false;

// Global state
static struct
{
    uint8_t hw_type;
    uint8_t safety_model;
    bool initialized;
    uint16_t alternative_experience;
} panda_state;

// Internal functions
static bool handle_control_read(uint8_t rhport, tusb_control_request_t const *request);
static bool handle_control_write(uint8_t rhport, tusb_control_request_t const *request);
static bool handle_control_data_stage(tusb_control_request_t const *request, uint8_t const *data, uint16_t len);
static bool try_send_from_fifo(const char *context);
// ------------------------------------------------------------
// USB transport layout
//
// reserved exclusively for panda-protocol CAN packets
// ------------------------------------------------------------

// Last CMD_ACK produced for a USB-originated command (PANDA_FLEXRAY_BOX_CMD_REPLY).
static uint8_t usb_cmd_reply[64];
static uint8_t usb_cmd_reply_len;

static void usb_box_cmd(uint8_t cmd, const uint8_t *args, uint8_t arg_len)
{
    uint8_t frame[64];
    if (arg_len > sizeof(frame) - 4) {
        arg_len = sizeof(frame) - 4;
    }
    frame[0] = CTRL_PROTO_VERSION;
    frame[1] = cmd;
    frame[2] = 0;
    frame[3] = arg_len;
    memcpy(&frame[4], args, arg_len);
    usb_cmd_reply_len = canfd_link_dispatch_cmd(frame, (uint8_t)(4 + arg_len), usb_cmd_reply);
}

// Panda CAN-packet wire format:
//   header[0] = (dlc<<4) | (bus<<1) | fd
//   header[1..4] = little-endian (address<<3)|(extended<<2)
//   header[5] = XOR checksum over header[0..4] and dat, s.t. XOR of the
//     whole packet (header[0..5]+dat) is 0
#define CANPACKET_HEAD_SIZE 6
static const uint8_t can_dlc_to_len[16] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};

// Reassembly buffer for CAN-send packets on EP3 OUT
static uint8_t can_send_accum[CANPACKET_HEAD_SIZE + MAX_FRAME_PAYLOAD_BYTES];
static uint16_t can_send_accum_len = 0;

static void handle_can_send_chunk(const uint8_t *data, uint16_t len)
{
    if ((uint32_t)can_send_accum_len + len > sizeof(can_send_accum)) {
        printf("CAN send accum overflow (%u + %u > %u), resyncing\n",
               can_send_accum_len, len, (unsigned)sizeof(can_send_accum));
        can_send_accum_len = 0;
        if (len > sizeof(can_send_accum)) {
            return; // this chunk alone can never fit; nothing more we can do with it
        }
    }
    memcpy(&can_send_accum[can_send_accum_len], data, len);
    can_send_accum_len = (uint16_t)(can_send_accum_len + len);

    uint32_t off = 0;
    while ((uint16_t)(can_send_accum_len - off) >= CANPACKET_HEAD_SIZE) {
        const uint8_t *header = &can_send_accum[off];
        uint8_t dlc = (header[0] >> 4) & 0x0F;
        uint16_t dat_len = can_dlc_to_len[dlc];
        if ((uint16_t)(can_send_accum_len - off - CANPACKET_HEAD_SIZE) < dat_len) {
            break; // incomplete packet -- wait for more data
        }
        const uint8_t *dat = &can_send_accum[off + CANPACKET_HEAD_SIZE];

        uint8_t checksum = 0;
        for (int i = 0; i < CANPACKET_HEAD_SIZE; i++) {
            checksum ^= header[i];
        }
        for (uint16_t i = 0; i < dat_len; i++) {
            checksum ^= dat[i];
        }

        if (checksum == 0) {
            uint32_t word_4b = (uint32_t)header[1] | ((uint32_t)header[2] << 8) |
                                ((uint32_t)header[3] << 16) | ((uint32_t)header[4] << 24);
            uint16_t address = (uint16_t)(word_4b >> 3);
            // No-op if address doesn't match any configured injection channel
            (void)injection_channel_submit_payload(address, dat, dat_len);
        } else {
            printf("CAN send packet checksum mismatch, dropping\n");
        }
        off += CANPACKET_HEAD_SIZE + dat_len;
    }

    uint16_t remaining = (uint16_t)(can_send_accum_len - off);
    if (remaining > 0 && off > 0) {
        memmove(can_send_accum, &can_send_accum[off], remaining);
    }
    can_send_accum_len = remaining;
}


// Placeholder for git version
const char *GITLESS_REVISION = "dev";

void panda_usb_init(void)
{
    // Initialize TinyUSB
    tud_init(0);

    // Initialize FlexRay FIFO
    flexray_fifo_init(&flexray_fifo);

    // Initialize panda state
    panda_state.hw_type = HW_TYPE_RED_PANDA;
    panda_state.safety_model = SAFETY_SILENT;
    panda_state.initialized = true;
    panda_state.alternative_experience = 0;

    printf("Panda USB initialized - VID:0x%04x PID:0x%04x\n", 0x3801, 0xddcc);
    last_usb_activity = get_absolute_time();
}

void panda_usb_task(void)
{
    tud_task();
#if CONSOLE_OVER_USB
    // Lets the box be reflashed over USB without touching the board.
    cdc_line_coding_t lc;
    tud_cdc_get_line_coding(&lc);
    if (lc.bit_rate == 1200) {
        sleep_ms(20);   // let the host see the SET_LINE_CODING status stage
        reset_usb_boot(0, 0);
    }
#endif
}

// TinyUSB vendor control transfer callback - this overrides the weak default implementation
#define VENDOR_CONTROL_BUFFER_SIZE FLEXRAY_CTRL_DATA_MAX

bool tud_vendor_control_xfer_cb(uint8_t rhport, uint8_t stage, tusb_control_request_t const *request)
{
    static tusb_control_request_t current_request_local;
    static uint8_t control_buffer[VENDOR_CONTROL_BUFFER_SIZE];

    switch (stage)
    {
    case CONTROL_STAGE_SETUP:
        // Store the request. We need it in the DATA stage to dispatch correctly.
        current_request_local = *request;
        pending_reset = false;
        pending_bootloader = false;

        if (request->bmRequestType & TUSB_DIR_IN_MASK)
        {
            // IN request
            return handle_control_read(rhport, request);
        }
        else
        {
            // OUT request
            if (request->wLength > 0)
            {
                if (request->wLength > sizeof(control_buffer))
                {
                    return false; // oversized control transfer, reject
                }
                // OUT with data: provide buffer for TinyUSB to receive data
                return tud_control_xfer(rhport, request, control_buffer, request->wLength);
            }
            else
            {
                // OUT with no data
                return handle_control_write(rhport, request);
            }
        }

    case CONTROL_STAGE_DATA:
        // Handle OUT data stage
        if (!(current_request_local.bmRequestType & TUSB_DIR_IN_MASK) && current_request_local.wLength > 0)
        {
            handle_control_data_stage(&current_request_local, control_buffer, current_request_local.wLength);
            // tud_control_status(rhport, request);
        }
        return true;

    case CONTROL_STAGE_ACK:
        // Execute delayed operations after status stage
        if (pending_reset)
        {
            watchdog_reboot(0, 0, 0);
        }
        else if (pending_bootloader)
        {
            reset_usb_boot(0, 0);
        }
        return true;

    default:
        // Let TinyUSB handle other stages like DATA
        return true;
    }
}

static bool handle_control_read(uint8_t rhport, tusb_control_request_t const *request)
{
    uint8_t response_data[64] = {0};
    uint16_t response_len = 0;

    switch (request->bRequest)
    {
    case PANDA_GET_HW_TYPE:
        // Return hardware type (Red Panda = 4 for CAN-FD support)
        response_data[0] = panda_state.hw_type;
        response_len = 1;
        // printf("Control Read: GET_HW_TYPE -> %d\n", response_data[0]);
        break;

    case PANDA_GET_MICROSECOND_TIMER:
        // Return microsecond timer value
        {
            uint32_t timer_val = time_us_32();
            memcpy(response_data, &timer_val, sizeof(timer_val));
            response_len = sizeof(timer_val);
            // printf("Control Read: GET_MICROSECOND_TIMER -> %lu\n", timer_val);
        }
        break;

    case PANDA_GET_FAN_RPM:
        // TODO: Implement fan RPM reading
        {
            uint16_t fan_rpm = 0; // Placeholder
            memcpy(response_data, &fan_rpm, sizeof(fan_rpm));
            response_len = sizeof(fan_rpm);
            // printf("Control Read: GET_FAN_RPM -> %d\n", fan_rpm);
        }
        break;

    case PANDA_GET_CAN_HEALTH_STATS:
        struct can_health_t * can_health = (struct can_health_t*)response_data;
        can_health->can_speed = 0;
        can_health->can_data_speed = 0;
        can_health->canfd_enabled = 0;
        can_health->brs_enabled = 0;
        can_health->canfd_non_iso = 0;
        response_len = sizeof(struct can_health_t);
        memcpy(response_data, can_health, response_len);
        // printf("Control Read: GET_CAN_HEALTH_STATS\n");
        break;

    case PANDA_GET_HEALTH_PACKET:
        struct health_t * health = (struct health_t*)response_data;
        health->uptime_pkt = 0;
        health->voltage_pkt = 0;
        health->current_pkt = 0;
        health->safety_tx_blocked_pkt = 0;
        health->safety_rx_invalid_pkt = 0;
        health->tx_buffer_overflow_pkt = 0;
        health->rx_buffer_overflow_pkt = 0;
        health->faults_pkt = 0;
        health->ignition_line_pkt = 1;
        health->ignition_can_pkt = 1;
        health->controls_allowed_pkt = 1;
        health->car_harness_status_pkt = 1;
        health->safety_mode_pkt = 17;
        health->safety_param_pkt = 0;
        health->fault_status_pkt = 0;
        health->power_save_enabled_pkt = 0;
        health->heartbeat_lost_pkt = 0;
        health->alternative_experience_pkt = panda_state.alternative_experience;
        health->interrupt_load_pkt = 0;
        health->fan_power = 0;
        health->safety_rx_checks_invalid_pkt = 0;
        health->spi_error_count_pkt = 0;
        health->sbu1_voltage_mV = 0;
        health->sbu2_voltage_mV = 0;
        health->som_reset_triggered = 0;
        response_len = sizeof(struct health_t);
        memcpy(response_data, health, response_len);
        // printf("Control Read: GET_HEALTH_PACKET\n");
        break;

    case PANDA_GET_SIGNATURE_PART1:
        response_len = 64;
        memset(response_data, 0, response_len);
        // printf("Control Read: PANDA_GET_SIGNATURE_PART1\n");
        break;

    case PANDA_GET_SIGNATURE_PART2:
        response_len = 64;
        memset(response_data, 0, response_len);
        // printf("Control Read: PANDA_GET_SIGNATURE_PART2\n");
        break;

    case PANDA_GET_GIT_VERSION:
        response_len = strlen(GITLESS_REVISION);
        memcpy(response_data, GITLESS_REVISION, response_len);
        // printf("Control Read: PANDA_GET_GIT_VERSION\n");
        break;


    case PANDA_GET_VERSIONS:
        response_data[0] = 17;
        response_data[1] = 4;
        response_data[2] = 5;
        response_len = 3;
        // printf("Control Read: PANDA_GET_VERSIONS\n");
        break;

    case PANDA_FLEXRAY_BOX_CMD_REPLY:
        response_len = usb_cmd_reply_len;
        memcpy(response_data, usb_cmd_reply, response_len);
        break;

    case PANDA_UART_READ:
        response_len = 0;
        memset(response_data, 'c', response_len);
        // printf("Control Read: PANDA_UART_READ\n");
        break;

    default:
        printf("Control Read: Unknown request 0x%02x\n", request->bRequest);
        return false;
    }

    // if (response_len >= 0)
    // {
        return tud_control_xfer(rhport, request, response_data, response_len);
    // }

    // return false;
}

static bool handle_control_write(uint8_t rhport, tusb_control_request_t const *request)
{
    bool handled = false;

    // Handle write requests without data - just process them
    switch (request->bRequest)
    {
    case PANDA_RESET_CAN_COMMS:
        // printf("Control Write: RESET_CAN_COMMS (request=0x%02x)\n", request->bRequest);
        flexray_fifo_init(&flexray_fifo);
        handled = true;
        break;

    case PANDA_SET_CAN_FD_AUTO_SWITCH:
        // printf("Control Write: SET_CAN_FD_AUTO_SWITCH -> %d\n", request->wValue);
        handled = true;
        break;

    case PANDA_SET_OBD_CAN_MUX_MODE:
        handled = true;
        break;

    case PANDA_SET_SAFETY_MODEL:
        panda_state.safety_model = request->wValue;
        // printf("Control Write: SET_SAFETY_MODEL -> %d, param %d\n", request->wValue, request->wIndex);
        handled = true;
        break;

    case PANDA_SET_ALT_EXPERIENCE:
        // Host writes two 16-bit values via wValue/wIndex. Save the first as alternative_experience.
        panda_state.alternative_experience = (uint16_t)request->wValue;
        handled = true;
        break;

    case PANDA_SET_CAN_SPEED_KBPS:
    case PANDA_SET_CAN_FD_DATA_BITRATE:
        // printf("Control Write: SET_CAN_SPEED_KBPS -> %d\n", request->wValue);
        handled = true;
        break;

    case PANDA_HEARTBEAT:
        canfd_link_touch_host_heartbeat();
        handled = true;
        break;

    case PANDA_SET_IR_POWER:
        // printf("Control Write: SET_IR_POWER -> %d\n", request->wValue);
        handled = true;
        break;

    case PANDA_SET_FAN_POWER:
        // printf("Control Write: SET_FAN_POWER -> %d\n", request->wValue);
        handled = true;
        break;

    case PANDA_ENTER_BOOTLOADER_MODE:
        // printf("Control Write: ENTER_BOOTLOADER_MODE, mode=%d\n", request->wValue);
        if (request->wValue == 0)
        { // Bootloader
            pending_bootloader = true;
        }
        handled = true;
        break;

    case PANDA_SYSTEM_RESET:
        // printf("Control Write: SYSTEM_RESET\n");
        pending_reset = true;
        handled = true;
        break;

    case PANDA_SET_POWER_SAVE_STATE:
        // printf("Control Write: SET_POWER_SAVE_STATE -> %d\n", request->wValue);
        handled = true;
        break;

    case PANDA_DISABLE_HEARTBEAT_CHECKS:
        // printf("Control Write: DISABLE_HEARTBEAT_CHECKS\n");
        handled = true;
        break;

    case PANDA_FLEXRAY_INJECTOR_ENABLE: {
        // wValue = enabled (0/1)
        uint8_t en = request->wValue != 0;
        usb_box_cmd(CMD_INJECTOR_ENABLE, &en, 1);
        handled = true;
        break;
    }

    case PANDA_FLEXRAY_CHANNEL_UNCONFIGURE: {
        // wValue = target_id
        uint8_t id[2] = {(uint8_t)request->wValue, (uint8_t)(request->wValue >> 8)};
        usb_box_cmd(CMD_CHANNEL_UNCONFIGURE, id, 2);
        handled = true;
        break;
    }

    default:
        printf("Control Write: Unknown request 0x%02x\n", request->bRequest);
        return false;
    }

    if (handled)
    {
        return tud_control_status(rhport, request);
    }

    return false;
}

static bool handle_control_data_stage(tusb_control_request_t const *request, uint8_t const *data, uint16_t len)
{
    // Process the received data for different commands
    switch (request->bRequest)
    {
    case PANDA_SET_CAN_FD_AUTO_SWITCH:
        printf("Control Data: SET_CAN_FD_AUTO_SWITCH -> %d\n", request->wValue);
        return true;

    case PANDA_SET_CAN_SPEED_KBPS:
        if (len >= 4) // Expect at least bus_id (2 bytes) + speed (2 bytes)
        {
            uint16_t bus_id = data[0] | (data[1] << 8);
            uint16_t speed_kbps = data[2] | (data[3] << 8);

            if (bus_id < 3) // We support up to 3 CAN buses
            {
                printf("Control Data: SET_CAN_SPEED_KBPS bus=%d speed=%d kbps\n", bus_id, speed_kbps);
            }
            else
            {
                printf("Control Data: SET_CAN_SPEED_KBPS invalid bus_id=%d\n", bus_id);
            }
        }
        else
        {
            printf("Control Data: SET_CAN_SPEED_KBPS insufficient data (got %d bytes)\n", len);
        }
        return true;

    case PANDA_SET_CAN_FD_DATA_BITRATE: // Renamed from SET_DATA_SPEED_KBPS
        if (len >= 4)                   // Expect at least bus_id (2 bytes) + speed (2 bytes)
        {
            uint16_t bus_id = data[0] | (data[1] << 8);
            uint16_t data_speed_kbps = data[2] | (data[3] << 8);

            if (bus_id < 3) // We support up to 3 CAN buses
            {
                printf("Control Data: SET_CAN_FD_DATA_BITRATE bus=%d data_speed=%d kbps\n", bus_id, data_speed_kbps);
            }
            else
            {
                printf("Control Data: SET_CAN_FD_DATA_BITRATE invalid bus_id=%d\n", bus_id);
            }
        }
        else
        {
            printf("Control Data: SET_CAN_FD_DATA_BITRATE insufficient data (got %d bytes)\n", len);
        }
        return true;

    case PANDA_FLEXRAY_INJECT_OVERRIDE:
        // [u16 id][u8 base][u16 len][len bytes slice] -- adjacency mechanism
        if (len >= 5) {
            uint16_t id = (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
            uint8_t base = data[2];
            uint16_t flen = (uint16_t)(data[3] | ((uint16_t)data[4] << 8));
            if ((uint16_t)(len - 5) >= flen) {
                (void)injector_submit_override(id, base, flen, &data[5]);
            }
        }
        return true;

    case PANDA_FLEXRAY_CHANNEL_CONFIGURE:
        // [u8 version][u8 field_len][field_len bytes of fields] -- identical to
        // CMD_CHANNEL_CONFIGURE's args; see docs/canfd_protocol.md.
        usb_box_cmd(CMD_CHANNEL_CONFIGURE, data, (uint8_t)(len > 60 ? 60 : len));
        return true;

    case PANDA_FLEXRAY_BOX_CMD:
        usb_cmd_reply_len = canfd_link_dispatch_cmd(data, (uint8_t)(len > 64 ? 64 : len), usb_cmd_reply);
        return true;

    case PANDA_FLEXRAY_CHANNEL_SUBMIT:
        // [u16 target_id][u16 len][len bytes payload] -- manual/debug path.
        // The primary path for a real openpilot integration is a normal CAN
        // send on EP3 (see handle_can_send_chunk()); this control-transfer
        // path exists for bench-test / manual tooling that doesn't want to
        // speak the full real-panda CAN packet format.
        if (len >= 4) {
            uint16_t target_id = (uint16_t)(data[0] | ((uint16_t)data[1] << 8));
            uint16_t plen = (uint16_t)(data[2] | ((uint16_t)data[3] << 8));
            if ((uint16_t)(len - 4) >= plen) {
                (void)injection_channel_submit_payload(target_id, &data[4], plen);
            }
        }
        return true;

    default:
        printf("Control Data: Unexpected request 0x%02x with %d bytes\n", request->bRequest, len);
        return false;
    }
}

//--------------------------------------------------------------------+
// TinyUSB Device State Callbacks
//--------------------------------------------------------------------+

// Invoked when device is mounted
void tud_mount_cb(void)
{
    printf("USB Device mounted\n");
    last_usb_activity = get_absolute_time();
}

// Invoked when device is unmounted
void tud_umount_cb(void)
{
    printf("USB Device unmounted - clearing application state\n");

    // Reset control transfer state - not strictly needed with new design but good practice
    // Reset application state but keep device configuration
    // Don't reset panda_state entirely as it may contain valid configuration

    printf("USB unmount completed - ready for reconnection\n");
}

// Invoked when usb bus is suspended
void tud_suspend_cb(bool remote_wakeup_en)
{
    (void)remote_wakeup_en;
    printf("USB Device suspended\n");
}

// Invoked when usb bus is resumed
void tud_resume_cb(void)
{
    printf("USB Device resumed\n");
}

//--------------------------------------------------------------------+
// TinyUSB Vendor Class Callbacks
//--------------------------------------------------------------------+

// Invoked when received data from host via OUT endpoint
void tud_vendor_rx_cb(uint8_t itf, uint8_t const *buffer, uint16_t bufsize)
{
    (void)itf;
    if (bufsize > 0)
    {
        handle_can_send_chunk(buffer, bufsize);
    }
    // Drain any additional data queued by USB core
    while (tud_vendor_available()) {
        uint8_t tmp[256];
        uint32_t n = tud_vendor_read(tmp, sizeof(tmp));
        if (n == 0) break;
        handle_can_send_chunk(tmp, (uint16_t)n);
    }
    last_usb_activity = get_absolute_time();
}

// Invoked when a transfer on Bulk IN endpoint is complete
void tud_vendor_tx_cb(uint8_t itf, uint32_t sent_bytes)
{
    (void)itf;
    (void)sent_bytes;

    // After a transfer is complete, try to send the next batch of data
    try_send_from_fifo("tx_cb trigger");
}

bool panda_flexray_fifo_push(const flexray_frame_t *frame)
{
    try_send_from_fifo("fifo_push");
    return flexray_fifo_push(&flexray_fifo, frame);
}

// Centralized function to trigger USB transmission from FIFO
static bool try_send_from_fifo(const char *context)
{
    (void)context;
    if (!tud_vendor_mounted() || flexray_fifo_is_empty(&flexray_fifo))
    {
        return false;
    }

    // Minimum record: 2-byte length + 1-byte source + 5-byte header + 0 payload + 3-byte CRC = 11 bytes
    const uint32_t MIN_RECORD_SIZE = 11u;

    uint32_t available_space = tud_vendor_write_available();
    if (available_space < MIN_RECORD_SIZE)
    {
        return false;
    }

    uint32_t total_sent = 0;
    bool sent_something = false;

    while (!flexray_fifo_is_empty(&flexray_fifo))
    {
        flexray_frame_t frame;
        // Peek first to preserve order in case we cannot send now
        if (!flexray_fifo_peek(&flexray_fifo, &frame))
        {
            break;
        }

        uint16_t payload_len_bytes = (uint16_t)(frame.payload_length_words * 2u);
        uint16_t body_len = (uint16_t)(1u /*source*/ + 5u /*header*/ + payload_len_bytes + 3u /*crc*/);
        uint16_t total_len = (uint16_t)(2u /*len field*/ + body_len);

        if (available_space < total_len)
        {
            // Not enough space for the head frame; stop and retry later
            break;
        }

        // Build record into a small stack buffer and write once
        uint8_t outbuf[2 + 1 + 5 + MAX_FRAME_PAYLOAD_BYTES + 3];
        outbuf[0] = (uint8_t)(body_len & 0xFF);
        outbuf[1] = (uint8_t)((body_len >> 8) & 0xFF);
        size_t w = 2;
        outbuf[w++] = source_decimal[frame.source & 0x0F];

        // Reconstruct 5-byte header
        uint8_t byte0 = (uint8_t)((frame.indicators << 3) | ((frame.frame_id >> 8) & 0x07));
        uint8_t byte1 = (uint8_t)(frame.frame_id & 0xFF);
        uint8_t byte2 = (uint8_t)((frame.payload_length_words << 1) | ((frame.header_crc >> 10) & 0x01));
        uint8_t byte3 = (uint8_t)((frame.header_crc >> 2) & 0xFF);
        uint8_t byte4 = (uint8_t)(((frame.header_crc & 0x03) << 6) | (frame.cycle_count & 0x3F));
        outbuf[w++] = byte0;
        outbuf[w++] = byte1;
        outbuf[w++] = byte2;
        outbuf[w++] = byte3;
        outbuf[w++] = byte4;

        // Payload (only used portion)
        if (payload_len_bytes > 0)
        {
            memcpy(&outbuf[w], frame.payload, payload_len_bytes);
            w += payload_len_bytes;
        }

        // 24-bit CRC big-endian
        outbuf[w++] = (uint8_t)((frame.frame_crc >> 16) & 0xFF);
        outbuf[w++] = (uint8_t)((frame.frame_crc >> 8) & 0xFF);
        outbuf[w++] = (uint8_t)(frame.frame_crc & 0xFF);

        // Write
        uint32_t written = tud_vendor_write(outbuf, (uint32_t)w);
        if (written != w)
        {
            // On partial write, stop loop; data will be retried next call
            break;
        }
        // Now we can safely pop the frame since it has been fully queued to USB
        (void)flexray_fifo_pop(&flexray_fifo, &frame);
        sent_something = true;
        total_sent += written;
        available_space = tud_vendor_write_available();

        // If buffer space drops low, flush early to free FIFO in USB core
        if (available_space < MIN_RECORD_SIZE)
        {
            break;
        }
    }

    if (sent_something)
    {
        tud_vendor_write_flush();
        return true;
    }
    return false;
}