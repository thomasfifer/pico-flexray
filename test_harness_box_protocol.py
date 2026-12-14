"""Hardware-free tests for harness_box_protocol.py. Run: python -m pytest tools/ (or python this file)."""
import hashlib
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import harness_box_protocol as P  # noqa: E402


def test_crc8_j1850_reference_vector():
  # Standard check value for CRC-8/SAE-J1850 over "123456789".
  assert P.crc8_j1850(b"123456789") == 0x4B


def test_heartbeat_roundtrip_and_detection():
  hb = P.Heartbeat(1, 0, (0, 1, 0), 0x01, True, False, True, True, False, False, True, True, 7, 1)
  raw = P.encode_heartbeat(hb)
  assert len(raw) == 8
  assert P.decode_heartbeat(raw) == hb
  # A corrupted frame (e.g. an unrelated message on an old box's bus) is not a heartbeat.
  assert P.decode_heartbeat(raw[:7] + bytes([raw[7] ^ 1])) is None


def test_fwd_canid_layout():
  cid = P.fwd_canid(P.FWD_TAG_SINGLE, 1, 0x0A, 33)
  assert 0x00080000 <= cid <= 0x000FFFFF
  assert P.decode_fwd_canid(cid) == (P.FWD_TAG_SINGLE, 1, 0x0A, 33)
  assert P.decode_fwd_canid(P.CANID_HEARTBEAT) is None
  # Never collides with the control block or with 11-bit mirrored IDs.
  top = P.fwd_canid(P.FWD_TAG_SEGMENTED, 3, 2047, 63)
  assert 0x7FF < top < P.CANID_HEARTBEAT


def test_segment_reassembly():
  payload = bytes(range(200))
  n = (len(payload) + 62) // 63
  r = P.SegmentReassembler()
  out = None
  for i in range(n):
    out = r.feed(0, 5, 2, bytes([(i << 4) | n]) + payload[i * 63:(i + 1) * 63])
  assert out == payload


def test_ota_chunks_cover_image_and_respect_sectors():
  image = os.urandom(3 * P.OTA_SECTOR_SIZE + 1234)
  frames = P.ota_data_frames(image)
  rebuilt = bytearray()
  for off, payload in frames:
    assert len(payload) in P.CANFD_LENGTHS
    (o,) = struct.unpack_from("<I", payload)
    assert o == off == len(rebuilt)
    n = min(len(payload) - 4, len(image) - off, P.OTA_SECTOR_SIZE - off % P.OTA_SECTOR_SIZE)
    # chunk never crosses a sector boundary
    assert off // P.OTA_SECTOR_SIZE == (off + n - 1) // P.OTA_SECTOR_SIZE
    rebuilt += payload[4:4 + n]
  assert bytes(rebuilt) == image
  assert hashlib.sha256(rebuilt).digest() == hashlib.sha256(image).digest()


def test_ota_begin_layout():
  b = P.build_ota_begin(1000, bytes(32), (1, 2, 3))
  assert len(b) == 41 and b[0] == P.OTA_OP_BEGIN and b[40] == 0x01


def test_cmd_and_subscribe_layout():
  c = P.build_cmd(P.CMD_SUBSCRIBE, 9, P.build_subscribe(P.SUB_MODE_LIST_REPLACE, [(0x0A, 3, 1)]))
  assert c[:4] == bytes([P.CTRL_PROTO_VERSION, P.CMD_SUBSCRIBE, 9, 6])
  assert c[4:] == bytes([2, 1, 0x0A, 0x00, 3, 1])
  cfg = P.build_channel_config(0x0A, 0x08, 1, 3, 1, True, 0, 0x80, 0x80)
  assert cfg[0] == 0x10 and cfg[1] == 10 and len(cfg) == 12


def test_log_reassembly():
  r = P.LogReassembler()
  text = "boot ok \u00e9\u4e2d\n"
  raw = text.encode()
  cut = raw.index("\u4e2d".encode()) + 1               # split inside a 3-byte character
  f1 = bytes([0, 0]) + raw[:cut] + b"\x00" + bytes(10)  # DLC padding after the NUL
  f2 = bytes([1, 0]) + raw[cut:] + b"\x00"
  assert r.feed(f1) + r.feed(f2) == text
  assert "lost" in r.feed(bytes([5, 0]) + b"x\x00")    # seq gap 2 -> 5
  assert "lost" in r.feed(bytes([6, 1]) + b"y\x00")    # box-side overflow flag


if __name__ == "__main__":
  for name, fn in list(globals().items()):
    if name.startswith("test_"):
      fn()
      print(f"ok  {name}")
