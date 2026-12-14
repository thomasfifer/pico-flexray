#!/usr/bin/env python3
"""
How many FlexRay frames can the box forward to the comma before the CAN-FD link backs up?

Run ON THE COMMA with openpilot stopped, car on (the box must see FlexRay traffic):
  sudo systemctl stop comma; pkill -f pandad
  cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo \
    /usr/local/venv/bin/python bench_subscribe_capacity.py
  sudo systemctl start comma

1. Inventory: subscribe frame IDs 0..2047 in blocks of 64 (cycles 0-7 only, to keep the load low) and
   record which IDs are on the bus, from which side, and their payload length.
2. Ramp: subscribe the first N active IDs on every cycle, for increasing N. Per step: delivered frames/s,
   box forwarded/dropped counters (STATUS page 0), and the arrival delay rebuilt from each frame's FlexRay
   cycle number. A delay that keeps growing = backlog. Stops at the first step with drops, a growing delay
   or an unacknowledged command.
3. Unsubscribe. If the comma's commands were starved, reset the box (it doesn't persist subscriptions).

Uses the box safety mode (volvo, param 16): relay split with normal forwarding, CMD SUBSCRIBE/GET_STATUS allowed.
"""
import statistics
import struct
import sys
import time

from panda import Panda
from opendbc.car.structs import CarParams
from opendbc.car import flexray_box as fb

SUB_NONE, SUB_REPLACE, SUB_APPEND = 0, 2, 3
MAX_ENTRIES_PER_CMD = 14
RAMP = [1, 2, 4, 8, 12, 16, 20, 24, 28, 32, 40, 48, 56, 64]
SETTLE_S, MEASURE_S = 2.0, 10.0


class Link:
  def __init__(self):
    self.p = Panda()
    self.p.set_safety_mode(CarParams.SafetyModel.volvo, 16)
    time.sleep(0.5)
    self.p.can_recv()
    self.seq = 0
    self.hh = 0
    self.next_hh = 0.0
    self.frames = []      # (t, frame_id, cycle, source, payload_len) for forwarded frames
    self.acks = {}        # seq -> ack bytes
    self.status = None
    self.collect = False

  def pump(self, secs):
    end = time.monotonic() + secs
    while True:
      now = time.monotonic()
      if now >= self.next_hh:
        self.p.send_heartbeat(engaged=False)
        try:
          self.p.can_send(fb.CANID_HOST_HEARTBEAT, bytes([self.hh & 0xFF]) + bytes(11), 1, fd=True)
        except Exception:
          pass
        self.hh += 1
        self.next_hh = now + 0.1
      for addr, dat, bus in self.p.can_recv():
        if bus != 1:
          continue
        t = time.monotonic()
        d = fb.decode_forward_id(addr)
        if d is not None:
          if self.collect:
            self.frames.append((t, d[2], d[3], d[1], len(dat)))
        elif addr == fb.CANID_CMD_ACK:
          self.acks[dat[1]] = bytes(dat)
        elif addr == fb.CANID_STATUS and dat[0] == 0:
          self.status = bytes(dat)
      if now >= end:
        return
      time.sleep(0.001)

  def cmd(self, c, args, timeout=1.0):
    self.seq = (self.seq + 1) & 0xFF
    seq = self.seq
    try:
      self.p.can_send(fb.CANID_CMD, fb.build_cmd(c, seq, args), 1, fd=True)
    except Exception:
      return None
    end = time.monotonic() + timeout
    while time.monotonic() < end and seq not in self.acks:
      self.pump(0.01)
    return self.acks.pop(seq, None)

  def subscribe(self, entries, cycle_mask=0, cycle_base=0):
    """entries: frame IDs. Returns True if every chunk was ACKed OK."""
    if not entries:
      a = self.cmd(fb.CMD_SUBSCRIBE, bytes([SUB_NONE, 0]))
      return a is not None and a[2] == 0
    ok = True
    for i in range(0, len(entries), MAX_ENTRIES_PER_CMD):
      chunk = entries[i:i + MAX_ENTRIES_PER_CMD]
      args = bytes([SUB_REPLACE if i == 0 else SUB_APPEND, len(chunk)])
      args += b''.join(struct.pack('<HBB', fid, cycle_mask, cycle_base) for fid in chunk)
      a = self.cmd(fb.CMD_SUBSCRIBE, args)
      ok = ok and a is not None and a[2] == 0
    return ok

  def get_status(self):
    self.status = None
    a = self.cmd(fb.CMD_GET_STATUS, b'\x00')
    end = time.monotonic() + 0.5
    while self.status is None and time.monotonic() < end:
      self.pump(0.01)
    if a is None or self.status is None:
      return None
    s = self.status
    u32 = lambda o: struct.unpack_from('<I', s, o)[0]
    return {'subs': s[21], 'tec': s[22], 'rec': s[23], 'forwarded': u32(38), 'drops': u32(42), 'rx_lost': u32(46)}


def cycle_period(samples):
  """Least-squares FlexRay cycle period from (t, cycle) of one frame ID, unwrapping the 6-bit cycle."""
  n, ns, ts = 0, [], []
  prev = None
  for t, c in samples:
    if prev is not None:
      n += (c - prev) % 64 or 64
    prev = c
    ns.append(n)
    ts.append(t)
  if len(ns) < 10:
    return None, ns, ts
  mn, mt = statistics.fmean(ns), statistics.fmean(ts)
  slope = sum((a - mn) * (b - mt) for a, b in zip(ns, ts)) / sum((a - mn) ** 2 for a in ns)
  return slope, ns, ts


def delay_stats(samples, period):
  """Arrival delay relative to the earliest-possible arrival, in ms, plus its growth (ms per s)."""
  _, ns, ts = cycle_period(samples)
  if len(ns) < 10 or period is None:
    return None
  x = [t - n * period for t, n in zip(ts, ns)]
  base = min(x)
  lag = sorted((v - base) * 1000 for v in x)
  mt, ml = statistics.fmean(ts), statistics.fmean((v - base) * 1000 for v in x)
  growth = sum((t - mt) * ((v - base) * 1000 - ml) for t, v in zip(ts, x)) / sum((t - mt) ** 2 for t in ts)
  return {'p50': lag[len(lag) // 2], 'p99': lag[int(len(lag) * 0.99)], 'max': lag[-1], 'growth_ms_per_s': growth}


def main():
  L = Link()
  L.pump(1.0)
  st = L.get_status()
  print("start STATUS:", st, flush=True)

  # 1. inventory
  print("--- inventory (cycles 0-7 of each 64) ---", flush=True)
  inventory = {}
  for start in range(0, 2048, 64):
    ids = list(range(start, start + 64))
    if not L.subscribe(ids, cycle_mask=0x38, cycle_base=0):
      print(f"  block {start}: SUBSCRIBE not acknowledged", flush=True)
    L.frames.clear()
    L.collect = True
    L.pump(1.2)
    L.collect = False
    for t, fid, cyc, src, ln in L.frames:
      e = inventory.setdefault(fid, {'src': set(), 'len': set(), 'n': 0})
      e['src'].add(src)
      e['len'].add(ln)
      e['n'] += 1
  L.subscribe([])
  active = sorted(inventory)
  print(f"active frame IDs: {len(active)}", flush=True)
  print("  " + ' '.join(f"{fid}:{'/'.join('VEIB'[s] for s in sorted(e['src']))}:{max(e['len'])}B"
                        for fid, e in sorted(inventory.items())), flush=True)
  if not active:
    print("no FlexRay traffic seen; is the car on?")
    return

  # 2. ramp
  print("--- ramp (every cycle) ---", flush=True)
  period = None
  for n in RAMP:
    if n > len(active):
      n = len(active)
    ids = active[:n]
    ok = L.subscribe(ids)
    L.pump(SETTLE_S)
    s0 = L.get_status()
    L.frames.clear()
    L.collect = True
    t0 = time.monotonic()
    L.pump(MEASURE_S)
    dt = time.monotonic() - t0
    L.collect = False
    s1 = L.get_status()
    per_id = {}
    for t, fid, cyc, src, ln in L.frames:
      per_id.setdefault(fid, []).append((t, cyc))
    ref = max(per_id, key=lambda k: len(per_id[k])) if per_id else None
    if period is None and ref is not None:
      period = cycle_period(per_id[ref])[0]
      print(f"FlexRay cycle period from frame {ref}: {period * 1000:.3f} ms ({1 / period:.1f} cycles/s)", flush=True)
    delays = [delay_stats(per_id[k], period) for k in per_id]
    delays = [d for d in delays if d]
    rate = len(L.frames) / dt
    fwd = drops = None
    if s0 and s1:
      fwd = (s1['forwarded'] - s0['forwarded']) / dt
      drops = s1['drops'] - s0['drops']
    worst = max(delays, key=lambda d: d['p99']) if delays else None
    print(f"N={n:2d}: sub_ack={ok} rx {rate:7.0f}/s  box fwd {fwd if fwd is None else round(fwd)}/s  drops {drops}  "
          f"status_ok={s0 is not None and s1 is not None}  "
          + (f"delay p50 {statistics.median(d['p50'] for d in delays):.1f} ms, worst p99 {worst['p99']:.1f} ms, "
             f"max {max(d['max'] for d in delays):.1f} ms, growth {max(d['growth_ms_per_s'] for d in delays):+.2f} ms/s"
             if delays else "no delay data"), flush=True)
    backlog = worst is not None and (worst['growth_ms_per_s'] > 2.0 or worst['p99'] > 50.0)
    if not ok or s1 is None or (drops or 0) > 0 or backlog:
      print(f"stopping at N={n}: " + ', '.join(r for r, c in (("command not acknowledged", not ok or s1 is None),
                                                         ("box dropped frames", (drops or 0) > 0),
                                                         ("backlog", backlog)) if c), flush=True)
      break
    if n == len(active):
      break

  # 3. clean up
  ok = L.subscribe([])
  print("unsubscribe acknowledged:", ok, flush=True)
  L.p.set_safety_mode(CarParams.SafetyModel.silent)
  sys.exit(0 if ok else 3)


if __name__ == "__main__":
  main()
