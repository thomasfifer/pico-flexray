"""Wire format of the comma <-> harness box CAN-FD link (panda bus 1).

Pure Python, no hardware dependencies: shared by tools/harness_box.py and by the
unit tests in tools/test_harness_box_protocol.py. Normative spec:
docs/canfd_protocol.md. Must stay in sync with src/canfd_protocol.h.
"""
from __future__ import annotations

import dataclasses
import struct

BUS = 1  # panda bus the harness box's J1 B10/B11 pair lands on

CTRL_PROTO_MAJOR = 1
CTRL_PROTO_MINOR = 2
CTRL_PROTO_VERSION = (CTRL_PROTO_MAJOR << 4) | CTRL_PROTO_MINOR

# Extended-ID control block
CANID_HEARTBEAT = 0x1FFFF000
CANID_STATUS = 0x1FFFF001
CANID_LOG = 0x1FFFF002
CANID_INVENTORY = 0x1FFFF003
CANID_CMD = 0x1FFFF010
CANID_CMD_ACK = 0x1FFFF011
CANID_HOST_HEARTBEAT = 0x1FFFF012
CANID_OTA_CTRL = 0x1FFFF020
CANID_OTA_DATA = 0x1FFFF021
CANID_OTA_ACK = 0x1FFFF022

# Forwarded FlexRay frames
FWD_TAG_SINGLE = 0x001
FWD_TAG_SEGMENTED = 0x002
FWD_SRC_NAMES = {0: "vehicle", 1: "ecu", 2: "injected", 3: "bypass"}

# Commands
CMD_GET_STATUS = 0x01
CMD_INJECTOR_ENABLE = 0x02
CMD_CHANNEL_CONFIGURE = 0x03
CMD_CHANNEL_UNCONFIGURE = 0x04
CMD_SUBSCRIBE = 0x05
CMD_ENTER_MITM = 0x06
CMD_ENTER_BYPASS = 0x07
CMD_SET_DATA_RATE = 0x08
CMD_REBOOT = 0x09
CMD_SET_LOG = 0x0A
CMD_GET_INVENTORY = 0x0B

LOG_LEVEL_OFF, LOG_LEVEL_NORMAL, LOG_LEVEL_VERBOSE = 0, 1, 2

STATUS_NAMES = {0: "OK", 1: "BAD_VERSION", 2: "BAD_LENGTH", 3: "UNKNOWN_CMD", 4: "BAD_ARG",
                5: "REFUSED", 6: "BUSY", 7: "NO_SPACE"}

SUB_MODE_NONE, SUB_MODE_ALL, SUB_MODE_LIST_REPLACE, SUB_MODE_LIST_APPEND = 0, 1, 2, 3

DATA_RATE_CODES = {"2m": 0, "5m": 1}
DATA_RATE_KBPS = {0: 2000, 1: 5000}

BYPASS_REASONS = {0: "none (MITM)", 1: "booting", 2: "non-power-on reset", 3: "self-check failed",
                  4: "FR1 ERRN fault", 5: "FR2 ERRN fault", 6: "core1 stall", 7: "commanded", 8: "OTA",
                  9: "one side silent"}

# OTA
OTA_OP_BEGIN, OTA_OP_COMMIT, OTA_OP_ABORT = 0x01, 0x02, 0x03
OTA_ACK_BEGIN, OTA_ACK_COMMIT, OTA_ACK_ABORT, OTA_ACK_PROGRESS = 0x01, 0x02, 0x03, 0x04
OTA_STATUS_NAMES = {0: "OK", 1: "BAD_STATE", 2: "BAD_LENGTH", 3: "HW_MISMATCH", 4: "TOO_LARGE",
                    5: "NO_PARTITION", 6: "FLASH", 7: "VERIFY", 8: "HASH", 9: "OUT_OF_ORDER",
                    10: "TIMEOUT", 11: "BUSY"}
OTA_SECTOR_SIZE = 4096
OTA_CHUNK = 60

CANFD_LENGTHS = (0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64)


def pad_to_canfd_len(data: bytes, fill: int = 0x00) -> bytes:
  for n in CANFD_LENGTHS:
    if n >= len(data):
      return bytes(data) + bytes([fill]) * (n - len(data))
  raise ValueError("CAN-FD payload longer than 64 bytes")


def crc8_j1850(data: bytes) -> int:
  """CRC-8/SAE-J1850: poly 0x1D, init 0xFF, xorout 0xFF, not reflected."""
  crc = 0xFF
  for b in data:
    crc ^= b
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
  return crc ^ 0xFF


@dataclasses.dataclass
class Heartbeat:
  proto_major: int
  proto_minor: int
  fw_version: tuple[int, int, int]
  hw_id: int
  mitm: bool
  injector: bool
  fr_vehicle_active: bool
  fr_ecu_active: bool
  tbyb_pending: bool
  bypass_latched: bool
  forward_all: bool
  host_alive: bool
  counter: int
  data_rate_code: int


def decode_heartbeat(data: bytes) -> Heartbeat | None:
  """Returns None unless `data` is a well-formed heartbeat (the comma's detection test)."""
  if len(data) < 8 or crc8_j1850(data[:7]) != data[7]:
    return None
  f = data[5]
  return Heartbeat(
    proto_major=data[0] >> 4, proto_minor=data[0] & 0xF,
    fw_version=(data[1], data[2], data[3]), hw_id=data[4],
    mitm=bool(f & 0x01), injector=bool(f & 0x02), fr_vehicle_active=bool(f & 0x04),
    fr_ecu_active=bool(f & 0x08), tbyb_pending=bool(f & 0x10), bypass_latched=bool(f & 0x20),
    forward_all=bool(f & 0x40), host_alive=bool(f & 0x80),
    counter=data[6] & 0x0F, data_rate_code=data[6] >> 4,
  )


def encode_heartbeat(hb: Heartbeat) -> bytes:
  """Mirror of the firmware's encoder (used by tests and bench simulators)."""
  f = (hb.mitm << 0) | (hb.injector << 1) | (hb.fr_vehicle_active << 2) | (hb.fr_ecu_active << 3) | \
      (hb.tbyb_pending << 4) | (hb.bypass_latched << 5) | (hb.forward_all << 6) | (hb.host_alive << 7)
  d = bytes([(hb.proto_major << 4) | hb.proto_minor, *hb.fw_version, hb.hw_id, f,
             (hb.counter & 0xF) | (hb.data_rate_code << 4)])
  return d + bytes([crc8_j1850(d)])


def fwd_canid(tag: int, src: int, frame_id: int, cycle: int) -> int:
  return (tag << 19) | ((src & 3) << 17) | ((frame_id & 0x7FF) << 6) | (cycle & 0x3F)


def decode_fwd_canid(can_id: int) -> tuple[int, int, int, int] | None:
  """Returns (tag, src, frame_id, cycle) for a forwarded-FlexRay CAN ID, else None."""
  tag = can_id >> 19
  if tag not in (FWD_TAG_SINGLE, FWD_TAG_SEGMENTED):
    return None
  return tag, (can_id >> 17) & 3, (can_id >> 6) & 0x7FF, can_id & 0x3F


class SegmentReassembler:
  """Rebuilds >64-byte FlexRay payloads from FWD_TAG_SEGMENTED frames."""

  def __init__(self):
    self._parts: dict[tuple[int, int, int], dict[int, bytes]] = {}

  def feed(self, src: int, frame_id: int, cycle: int, data: bytes) -> bytes | None:
    idx, count = data[0] >> 4, data[0] & 0xF
    key = (src, frame_id, cycle)
    parts = self._parts.setdefault(key, {})
    if idx == 0:
      parts.clear()
    parts[idx] = bytes(data[1:])
    if len(parts) == count and all(i in parts for i in range(count)):
      del self._parts[key]
      return b"".join(parts[i] for i in range(count))
    return None


def build_cmd(cmd: int, seq: int, args: bytes = b"") -> bytes:
  if len(args) > 60:
    raise ValueError("CMD args are limited to 60 bytes")
  return bytes([CTRL_PROTO_VERSION, cmd, seq & 0xFF, len(args)]) + bytes(args)


def build_subscribe(mode: int, entries: list[tuple[int, int, int]] = ()) -> bytes:
  """entries: (frame_id, cycle_mask, cycle_base). At most 14 per message (use APPEND for more)."""
  if len(entries) > 14:
    raise ValueError("at most 14 subscription entries per SUBSCRIBE")
  out = bytes([mode, len(entries)])
  for fid, mask, base in entries:
    out += struct.pack("<HBB", fid, mask, base)
  return out


def build_channel_config(target_id: int, source_mask: int, direction: int, cycle_mask: int, cycle_base: int,
                         gate_enabled: bool = False, gate_byte_offset: int = 0, gate_mask: int = 0,
                         gate_expect: int = 0) -> bytes:
  fields = struct.pack("<HBBBBBBBB", target_id, source_mask, direction, cycle_mask, cycle_base,
                       int(gate_enabled), gate_byte_offset, gate_mask, gate_expect)
  return bytes([0x10, len(fields)]) + fields


@dataclasses.dataclass
class CmdAck:
  cmd: int
  seq: int
  status: int
  reply: bytes

  @property
  def status_name(self) -> str:
    return STATUS_NAMES.get(self.status, f"0x{self.status:02x}")


def decode_cmd_ack(data: bytes) -> CmdAck | None:
  if len(data) < 3:
    return None
  return CmdAck(data[0], data[1], data[2], bytes(data[3:]))


def decode_status(data: bytes) -> dict:
  page = data[0]
  u32 = lambda o: struct.unpack_from("<I", data, o)[0]  # noqa: E731
  if page == 0:
    flags = data[18]
    return {
      "page": 0,
      "proto": f"{data[1] >> 4}.{data[1] & 0xF}",
      "fw_version": f"{data[2]}.{data[3]}.{data[4]}",
      "hw_id": data[5],
      "git_hash": f"{u32(6):08x}",
      "reset_reason_raw": f"0x{u32(10):08x}",
      "mitm": bool(data[14]),
      "bypass_reason": BYPASS_REASONS.get(data[15], data[15]),
      "last_self_check_fail_bits": f"0x{data[16]:02x}",
      "boot_partition": struct.unpack_from("<b", data, 17)[0],
      "buy_pending": bool(flags & 1), "ota_reverted": bool(flags & 2), "ota_session": bool(flags & 4),
      "errn_fr1_ok": bool(flags & 8), "errn_fr2_ok": bool(flags & 16), "tcan_ok": bool(flags & 32),
      "injector": bool(flags & 64), "host_alive": bool(flags & 128),
      "data_rate": {0: "2M", 1: "5M"}.get(data[19], data[19]),
      "forward_mode": {0: "none", 1: "all", 2: "list"}.get(data[20], data[20]),
      "subscriptions": data[21],
      "tec": data[22], "rec": data[23],
      "error_passive": bool(data[24] & 1), "bus_off": bool(data[24] & 2),
      "auto_retransmit": bool(data[24] & 4), "forward_paused": bool(data[24] & 8),
      "lec": data[25] & 7, "dlec": (data[25] >> 4) & 7,
      "uptime_s": u32(26), "bus_off_count": u32(30), "spi_errors": u32(34),
      "fwd_sent": u32(38), "fwd_dropped_full": u32(42), "rx_lost": u32(46),
      "rate_fallbacks": u32(50), "cmd_count": u32(54), "can_rx_count": u32(58),
      "log_level": data[62],
    }
  if page == 1:
    channels = []
    for i in range(4):
      c = data[24 + i * 10: 34 + i * 10]
      if c[2]:
        channels.append({"target_id": f"0x{c[0] | (c[1] << 8):03x}",
                         "inject_fire": struct.unpack_from("<I", c, 4)[0],
                         "not_armed_low16": c[8] | (c[9] << 8)})
    return {"page": 1, "flexray_valid": u32(4), "flexray_parse_fail": u32(8), "mirrored_rx": u32(12),
            "flexray_null": u32(16), "fwd_injected": u32(20), "channels": channels}
  return {"page": page, "raw": data.hex()}


INVENTORY_SOURCES = {"vehicle": 0, "ecu": 1, "bypass": 3}
INVENTORY_FLAG_LAST_PAGE = 0x01
INVENTORY_FLAG_TABLE_FULL = 0x02
INVENTORY_ENTRY_LEN_CHANGED = 0x01


@dataclasses.dataclass(frozen=True)
class InventoryEntry:
  frame_id: int
  len_words: int
  flags: int
  data_cycles: int   # bit n set = a data (non-null) frame was seen in cycle n
  null_cycles: int   # bit n set = a null frame was seen in cycle n

  @property
  def length_changed(self) -> bool:
    return bool(self.flags & INVENTORY_ENTRY_LEN_CHANGED)


def build_get_inventory(source: int, start_id: int = 0) -> bytes:
  return struct.pack("<BH", source, start_id)


def decode_inventory(data: bytes) -> tuple[int, int, list[InventoryEntry]] | None:
  """INVENTORY frame -> (source, header flags, entries)."""
  if len(data) < 3 or data[2] > 3 or len(data) < 3 + 20 * data[2]:
    return None
  entries = []
  for i in range(data[2]):
    fid, lw, fl, dc, nc = struct.unpack_from("<HBBQQ", data, 3 + 20 * i)
    entries.append(InventoryEntry(fid, lw, fl, dc, nc))
  return data[0], data[1], entries


def decode_inventory_ack(reply: bytes) -> tuple[int, int] | None:
  """GET_INVENTORY ACK reply -> (next_start_id (0 = done), total IDs in the bucket)."""
  if len(reply) < 4:
    return None
  return struct.unpack_from("<HH", reply)  # type: ignore[return-value]


def cycles_str(mask: int) -> str:
  """Compact cycle set: '-', 'all', '%4==0' (every 4th cycle from 0), or a list."""
  if mask == 0:
    return "-"
  if mask == (1 << 64) - 1:
    return "all"
  for period in (2, 4, 8, 16, 32, 64):
    for base in range(period):
      if mask == sum(1 << c for c in range(base, 64, period)):
        return f"%{period}=={base}"
  return ",".join(str(c) for c in range(64) if mask >> c & 1)


class LogReassembler:
  """Turns LOG frames ([seq][flags][utf-8 text][0x00]) back into text.

  Chunks are concatenated in arrival order; a gap in `seq` or the box's "bytes
  lost" flag is reported inline so a reader can tell the log is incomplete.
  """

  def __init__(self):
    self._expect: int | None = None
    self._pending = b""

  def feed(self, data: bytes) -> str:
    if len(data) < 3:
      return ""
    seq, flags = data[0], data[1]
    text = bytes(data[2:]).split(b"\x00", 1)[0]
    marker = ""
    if (self._expect is not None and seq != self._expect) or (flags & 1):
      marker = "\n[... log bytes lost ...]\n"
    self._expect = (seq + 1) & 0xFF
    # Decode incrementally so a multi-byte character split across chunks survives.
    buf = self._pending + text
    try:
      out = buf.decode("utf-8")
      self._pending = b""
    except UnicodeDecodeError as e:
      out = buf[:e.start].decode("utf-8", errors="replace")
      self._pending = buf[e.start:] if len(buf) - e.start < 4 else b""
    return marker + out


def build_ota_begin(size: int, sha256: bytes, version: tuple[int, int, int], hw_id: int = 0x01) -> bytes:
  assert len(sha256) == 32
  return bytes([OTA_OP_BEGIN]) + struct.pack("<I", size) + sha256 + bytes([*version, hw_id])


def ota_data_frames(image: bytes) -> list[tuple[int, bytes]]:
  """Splits an image into (offset, OTA_DATA payload) pairs.

  Chunks never straddle a 4 KiB sector (the box flushes per sector) and every payload
  length is a valid CAN-FD length: 60-byte chunks give 64-byte frames, and a sector's
  last chunk is 4096 % 60 = 16 bytes (20-byte frame). The image's final chunk is
  padded with 0xFF; the box ignores bytes past the declared image size.
  """
  frames = []
  for sector_start in range(0, len(image), OTA_SECTOR_SIZE):
    sector_end = min(sector_start + OTA_SECTOR_SIZE, len(image))
    off = sector_start
    while off < sector_end:
      n = min(OTA_CHUNK, sector_end - off)
      payload = pad_to_canfd_len(struct.pack("<I", off) + image[off:off + n], fill=0xFF)
      frames.append((off, payload))
      off += n
  return frames


@dataclasses.dataclass
class OtaAck:
  kind: int
  status: int
  payload: bytes

  @property
  def status_name(self) -> str:
    return OTA_STATUS_NAMES.get(self.status, f"0x{self.status:02x}")

  @property
  def next_offset(self) -> int | None:
    if self.kind == OTA_ACK_PROGRESS and len(self.payload) >= 4:
      return struct.unpack_from("<I", self.payload)[0]
    return None


def decode_ota_ack(data: bytes) -> OtaAck | None:
  if len(data) < 2:
    return None
  return OtaAck(data[0], data[1], bytes(data[2:]))
