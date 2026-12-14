#!/usr/bin/env python3
"""
Lossless FlexRay logger for the harness box's USB stream (both channels, null frames included).

  sudo python3 flexray_usb_logger.py record [--out DIR] [--seconds N]   # Ctrl+C (or SIGTERM) to stop
  python3 flexray_usb_logger.py stats FILE.frlog                         # rates, sources, cycle gaps
  python3 flexray_usb_logger.py csv FILE.frlog [OUT.csv]                 # same columns as flexray_stream_recorder.py

Why not flexray_stream_recorder.py: it parses each 64 KB read in Python before issuing the next one, and the
box only buffers ~45 ms (256-frame FIFO + 8 KB USB TX buffer at ~430 KB/s), so it loses ~25% of frames at the
car's ~10k frames/s. Here a reader thread keeps a USB read outstanding (libusb releases the GIL) and only
appends raw bytes; parsing happens offline.

.frlog format: magic b"FRLOG1\\n", u64 wall-clock ns at start, then chunks of [u64 monotonic ns][u32 len][len
bytes of the raw USB stream]. The stream is the box's variable-length records: [u16 len_le][u8 src][5 B header]
[payload][3 B crc]; src 1 = FR1 (ECU side, J3), 2 = FR2 (vehicle side, J4). Per-frame timing comes from the
FlexRay cycle counter (5.000 ms cycles); chunk timestamps only bound it.
"""
import argparse
import csv
import os
import queue
import signal
import struct
import sys
import threading
import time
from datetime import datetime

MAGIC = b"FRLOG1\n"
PANDA_VID, PANDA_PID = 0x3801, 0xddcc
EP_IN = 0x81
READ_SIZE = 16384
MIN_BODY_LEN = 11


def find_box():
  import usb.core
  return usb.core.find(idVendor=PANDA_VID, idProduct=PANDA_PID)


class Recorder:
  """Records the box's USB stream to one .frlog file until stop() or until the box disappears."""
  FSYNC_S = 5.0     # bound what a power cut (car switched off) can lose
  STATS_S = 30.0

  def __init__(self, dev, out_dir, owner=None):
    import usb.core
    self.usb = usb.core
    self.dev = dev
    try:
      dev.set_configuration()
    except usb.core.USBError:
      pass  # already configured (the CDC console is attached)
    os.makedirs(out_dir, exist_ok=True)
    self.path = os.path.join(out_dir, f"flexray_{datetime.now().strftime('%Y%m%d_%H%M%S')}.frlog")
    self.owner = owner          # (uid, gid) to chown the file to when running as root
    self.q = queue.Queue(maxsize=4096)
    self._stop = threading.Event()
    self.dead = threading.Event()   # set when the box went away (unplugged, reset)
    self.stats = {'bytes': 0, 'reads': 0, 'qfull': 0, 'errors': 0}
    self.last_error = None
    self._reader = threading.Thread(target=self._read_loop, daemon=True)
    self._writer = threading.Thread(target=self._write_loop, daemon=True)

  def start(self):
    self._reader.start()
    self._writer.start()
    print(f"recording to {self.path}", flush=True)

  def alive(self):
    return not self.dead.is_set() and self._writer.is_alive()

  def stop(self):
    self._stop.set()
    self._reader.join(timeout=2)
    self._writer.join(timeout=5)
    # Release the claimed interface/handle, or the next Recorder on this box gets "busy" on every read.
    try:
      import usb.util
      usb.util.dispose_resources(self.dev)
    except Exception:
      pass
    if self.last_error is not None:
      print(f"last USB error: {self.last_error!r}", flush=True)
    try:
      size = os.path.getsize(self.path)
    except OSError:
      return
    if self.stats['bytes'] == 0:
      os.remove(self.path)
      print(f"no data, removed {self.path}", flush=True)
      return
    if self.owner:
      os.chown(self.path, *self.owner)
    print(f"closed {self.path} ({size / 1e6:.1f} MB)", flush=True)

  def _read_loop(self):
    consecutive_errors = 0
    while not self._stop.is_set():
      try:
        data = self.dev.read(EP_IN, READ_SIZE, timeout=500)
        consecutive_errors = 0
      except self.usb.USBTimeoutError:
        continue
      except self.usb.USBError as e:
        self.stats['errors'] += 1
        self.last_error = e
        consecutive_errors += 1
        if e.errno == 19 or consecutive_errors >= 20:   # ENODEV: unplugged / reset
          self.dead.set()
          return
        time.sleep(0.05)
        continue
      if data:
        try:
          self.q.put_nowait((time.monotonic_ns(), bytes(data)))
        except queue.Full:
          self.stats['qfull'] += 1
        self.stats['bytes'] += len(data)
        self.stats['reads'] += 1

  def _write_loop(self):
    with open(self.path, 'wb', buffering=1 << 20) as f:
      f.write(MAGIC + struct.pack('<Q', time.time_ns()))
      t0 = time.monotonic()
      next_sync, next_stats = t0 + self.FSYNC_S, t0 + self.STATS_S
      while not (self._stop.is_set() or self.dead.is_set()) or not self.q.empty():
        try:
          ts, data = self.q.get(timeout=0.2)
          f.write(struct.pack('<QI', ts, len(data)))
          f.write(data)
        except queue.Empty:
          pass
        now = time.monotonic()
        if now >= next_sync:
          f.flush()
          os.fsync(f.fileno())
          next_sync = now + self.FSYNC_S
        if now >= next_stats:
          el = now - t0
          s = self.stats
          print(f"{el:6.0f} s  {s['bytes'] / el / 1024:6.0f} KiB/s  ~{s['bytes'] / el / 43:6.0f} frames/s  "
                f"queue-full {s['qfull']}  usb errors {s['errors']}", flush=True)
          next_stats = now + self.STATS_S
      f.flush()
      os.fsync(f.fileno())


def record(out_dir, seconds):
  dev = find_box()
  if dev is None:
    sys.exit("box not found (VID:PID 3801:ddcc)")
  rec = Recorder(dev, out_dir)
  stop = threading.Event()
  signal.signal(signal.SIGINT, lambda *_: stop.set())
  signal.signal(signal.SIGTERM, lambda *_: stop.set())
  rec.start()
  t0 = time.monotonic()
  while not stop.is_set() and rec.alive() and not (seconds and time.monotonic() - t0 >= seconds):
    time.sleep(0.2)
  if not rec.alive():
    print("box went away", flush=True)
  rec.stop()


def iter_chunks(path):
  with open(path, 'rb') as f:
    if f.read(len(MAGIC)) != MAGIC:
      sys.exit(f"{path}: not a .frlog file")
    start_wall_ns, = struct.unpack('<Q', f.read(8))
    while True:
      hdr = f.read(12)
      if len(hdr) < 12:
        return
      ts, n = struct.unpack('<QI', hdr)
      yield start_wall_ns, ts, f.read(n)


def iter_frames(path):
  """Yields (wall_time_s, src, indicators, frame_id, payload_len_words, header_crc, cycle, payload, frame_crc)."""
  buf = b''
  t_offset = None
  for start_wall_ns, ts, data in iter_chunks(path):
    if t_offset is None:
      t_offset = start_wall_ns - ts
    buf += data
    i, n = 0, len(buf)
    while i + 2 <= n:
      body_len = buf[i] | (buf[i + 1] << 8)
      if body_len < MIN_BODY_LEN:
        i += 1
        continue
      if i + 2 + body_len > n:
        break
      h = buf[i + 3:i + 8]
      plw = (h[2] >> 1) & 0x7F
      if 5 + plw * 2 + 3 != body_len - 1:
        i += 1   # resync
        continue
      payload = buf[i + 8:i + 8 + plw * 2]
      crc = buf[i + 8 + plw * 2:i + 11 + plw * 2]
      yield ((ts + t_offset) / 1e9, buf[i + 2], h[0] >> 3, ((h[0] & 0x07) << 8) | h[1], plw,
             ((h[2] & 0x01) << 10) | (h[3] << 2) | (h[4] >> 6), h[4] & 0x3F, payload,
             (crc[0] << 16) | (crc[1] << 8) | crc[2])
      i += 2 + body_len
    buf = buf[i:]


def stats(path):
  import collections
  per = collections.defaultdict(list)
  t_first = t_last = None
  total = nulls = 0
  for t, src, ind, fid, plw, hcrc, cyc, payload, fcrc in iter_frames(path):
    per[(fid, src)].append(cyc)
    total += 1
    nulls += ((ind >> 2) & 1) == 0
    t_first = t if t_first is None else t_first
    t_last = t
  dur = (t_last - t_first) if total else 0
  print(f"{total} frames in {dur:.1f} s = {total / max(dur, 1e-9):.0f}/s, null frames {nulls / max(dur, 1e-9):.0f}/s")
  steps = collections.Counter()
  for cycles in per.values():
    for a, b in zip(cycles, cycles[1:]):
      steps[(b - a) % 64 or 64] += 1
  print("cycle steps per frame ID (1 = no frame missed):", dict(sorted(steps.items())[:8]))
  print("per ID (src 1 = ECU/FR1, 2 = vehicle/FR2), frames/s:")
  print("  " + ' '.join(f"{fid}/{src}:{len(c) / max(dur, 1e-9):.0f}" for (fid, src), c in sorted(per.items())))


def to_csv(path, out):
  with open(out, 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['timestamp', 'source', 'indicators', 'frame_id', 'payload_length_words', 'header_crc',
                'cycle_count', 'payload', 'frame_crc'])
    for t, src, ind, fid, plw, hcrc, cyc, payload, fcrc in iter_frames(path):
      w.writerow([datetime.fromtimestamp(t).isoformat(), src, format(ind, '05b'), fid, plw, f"0x{hcrc:x}", cyc,
                  payload.hex(), f"0x{fcrc:x}"])
  print(f"wrote {out}")


def main():
  ap = argparse.ArgumentParser()
  sub = ap.add_subparsers(dest='cmd', required=True)
  r = sub.add_parser('record')
  r.add_argument('--out', default=os.path.expanduser('~pi/frlog'))
  r.add_argument('--seconds', type=float, default=0)
  s = sub.add_parser('stats')
  s.add_argument('file')
  c = sub.add_parser('csv')
  c.add_argument('file')
  c.add_argument('out', nargs='?')
  a = ap.parse_args()
  if a.cmd == 'record':
    record(a.out, a.seconds)
  elif a.cmd == 'stats':
    stats(a.file)
  else:
    to_csv(a.file, a.out or os.path.splitext(a.file)[0] + '.csv')


if __name__ == '__main__':
  main()
