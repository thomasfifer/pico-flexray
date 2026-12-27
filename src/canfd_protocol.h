#ifndef CANFD_PROTOCOL_H
#define CANFD_PROTOCOL_H

// Wire constants for the comma <-> harness box link on panda bus 1.
// Normative description: docs/canfd_protocol.md. Keep tools/harness_box.py in sync.

// Control protocol version, reported in heartbeat byte 0 and checked on every CMD.
// Major: breaking change (a CMD with a different major is rejected).
// Minor: backwards-compatible additions.
#define CTRL_PROTO_MAJOR 1
#define CTRL_PROTO_MINOR 4  // 4: SUBSCRIBE entries with a stride (SUB_STRIDE_FLAG)
#define CTRL_PROTO_VERSION ((CTRL_PROTO_MAJOR << 4) | CTRL_PROTO_MINOR)

// --- Extended (29-bit) control block ---
#define CANID_HEARTBEAT       0x1FFFF000u  // box -> comma, 10 Hz until the comma is heard, then 1 Hz; classic CAN, 8 bytes
#define CANID_STATUS          0x1FFFF001u  // box -> comma, on GET_STATUS, FD 64 bytes
#define CANID_LOG             0x1FFFF002u  // box -> comma, console log stream (dev/test only)
#define CANID_INVENTORY       0x1FFFF003u  // box -> comma, on GET_INVENTORY, FD 64 bytes
#define CANID_CMD             0x1FFFF010u  // comma -> box
#define CANID_CMD_ACK         0x1FFFF011u  // box -> comma
#define CANID_HOST_HEARTBEAT  0x1FFFF012u  // comma -> box, ~10 Hz
#define CANID_OTA_CTRL        0x1FFFF020u  // comma -> box
#define CANID_OTA_DATA        0x1FFFF021u  // comma -> box
#define CANID_OTA_ACK         0x1FFFF022u  // box -> comma

// --- Forwarded FlexRay traffic (box -> comma), extended IDs ---
//   bits [28:19] tag, [18:17] source, [16:6] FlexRay frame ID, [5:0] cycle count
#define FWD_TAG_SINGLE        0x001u       // payload <= 64 bytes, one CAN-FD frame
#define FWD_TAG_SEGMENTED     0x002u       // payload > 64 bytes, byte 0 = seg_index<<4 | seg_count
#define FWD_SRC_VEHICLE       0u           // received on FR2 (vehicle harness side, J4)
#define FWD_SRC_ECU           1u           // received on FR1 (ECU / VCU module side, J3)
#define FWD_SRC_INJECTED      2u           // the frame the box itself transmitted
#define FWD_SRC_BYPASS        3u           // received while in bypass (bus bridged, side unknown)
#define FWD_CANID(tag, src, fid, cyc) \
    ((((uint32_t)(tag)) << 19) | (((uint32_t)(src) & 3u) << 17) | \
     (((uint32_t)(fid) & 0x7FFu) << 6) | ((uint32_t)(cyc) & 0x3Fu))

// --- Standard (11-bit) IDs, comma -> box: injection payloads, one ID per channel (its payload_id;
//     target_id by default, so ID N = payload for FlexRay frame N) ---

// --- CMD opcodes: CMD payload = [proto_ver][cmd][seq][arg_len][args...] ---
#define CMD_GET_STATUS          0x01  // args: [page] 0-4
#define CMD_INJECTOR_ENABLE     0x02  // args: [enable]
#define CMD_CHANNEL_CONFIGURE   0x03  // args: [schema_ver][field_len][fields...]
#define CMD_CHANNEL_UNCONFIGURE 0x04  // args: [u16 payload_id, or target_id = all its channels]
#define CMD_SUBSCRIBE           0x05  // args: [mode][count][count x {u16 id, u8 cycle_mask, u8 cycle_base}]
#define CMD_ENTER_MITM          0x06
#define CMD_ENTER_BYPASS        0x07
#define CMD_SET_DATA_RATE       0x08  // args: [rate code]
#define CMD_REBOOT              0x09  // args: [0x5A]
#define CMD_SET_LOG             0x0A  // args: [level] 0 off, 1 console log, 2 + verbose; reply: [level]
#define CMD_GET_INVENTORY       0x0B  // args: [source][u16 start_id]; INVENTORY frames, then reply: [u16 next_start_id][u16 total_ids]

// CMD_ACK payload = [cmd][seq][status][reply...]
#define ST_OK            0
#define ST_BAD_VERSION   1
#define ST_BAD_LENGTH    2
#define ST_UNKNOWN_CMD   3
#define ST_BAD_ARG       4
#define ST_REFUSED       5
#define ST_BUSY          6
#define ST_NO_SPACE      7

// SUBSCRIBE modes
#define SUB_MODE_NONE         0
#define SUB_MODE_ALL          1
#define SUB_MODE_LIST_REPLACE 2
#define SUB_MODE_LIST_APPEND  3

// SUBSCRIBE entry {u16 id, u8 cycle_mask, u8 cycle_base}: with this bit in cycle_mask the entry forwards every Nth
// received occurrence of the frame instead, N = cycle_base (1-255), whatever the cycle. An N that doesn't divide the
// frame's occurrences in 64 cycles (e.g. 17) walks through all of its cycles in turn. The count starts at the entry's
// place in the list (mod N), so entries with the same N take turns instead of firing together. (Protocol minor 4.)
#define SUB_STRIDE_FLAG       0x80

// Heartbeat byte 5 flags
#define HB_FLAG_MITM            (1u << 0)
#define HB_FLAG_INJECTOR        (1u << 1)
#define HB_FLAG_FR_VEH_ACTIVE   (1u << 2)
#define HB_FLAG_FR_ECU_ACTIVE   (1u << 3)
#define HB_FLAG_TBYB_PENDING    (1u << 4)
#define HB_FLAG_BYPASS_LATCHED  (1u << 5)
#define HB_FLAG_FORWARD_ALL     (1u << 6)
#define HB_FLAG_HOST_ALIVE      (1u << 7)

#endif // CANFD_PROTOCOL_H
