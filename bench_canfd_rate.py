#!/usr/bin/env python3
"""
Bench test of the box <-> panda CAN-FD link at 2M and 5M data rates (plan-harness-box.md §1a).

Run ON THE COMMA with openpilot stopped (it owns the panda otherwise):
  sudo systemctl stop comma; pkill -f pandad
  cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo \
    /usr/local/venv/bin/python bench_canfd_rate.py
  sudo systemctl start comma

Phases: 2M baseline, 2M burst (50 GET_STATUS/s -> 50 x 64-byte STATUS replies/s), SET_DATA_RATE 1 +
panda 5000 kbps, 5M soak, 5M burst, back to 2M. Prints box heartbeats/replies and panda bus-1 error
counters per phase. Uses the debug allOutput safety mode (box safety blocks CMD 0x08) plus set_obd(True),
because the rev1 box's link is on the CAN3 pins.

2026-12-12 baseline (comma 4, box rev1, short comma cable): 2M clean, including the burst (0 errors);
5M fails because the panda FDCAN has no transmitter delay compensation. See the plan for details.
"""
import time

from panda import Panda
from opendbc.car.structs import CarParams
from opendbc.car import flexray_box as fb

CMD_SET_DATA_RATE = 0x08


def main():
  p = Panda()
  p.set_safety_mode(CarParams.SafetyModel.allOutput, 0)
  p.set_obd(True)
  time.sleep(0.5)
  p.can_recv()
  seq = [0]
  hh = [0]

  def cmd(c, args=b''):
    seq[0] = (seq[0] + 1) & 0xFF
    p.can_send(fb.CANID_CMD, fb.build_cmd(c, seq[0], args), 1, fd=True)

  def phase(label, secs, status_every=5.0, burst_hz=0):
    h0 = p.can_health(1)
    hb, status, acks = [], [], []
    t0 = time.monotonic()
    next_st = next_hh = 0.0
    sent = send_err = 0
    while time.monotonic() - t0 < secs:
      now = time.monotonic() - t0
      try:
        if now >= next_hh:
          p.send_heartbeat(engaged=False)
          p.can_send(fb.CANID_HOST_HEARTBEAT, bytes([hh[0] & 0xFF]) + bytes(11), 1, fd=True)
          hh[0] += 1
          next_hh += 0.1
        if burst_hz or now >= next_st:
          cmd(fb.CMD_GET_STATUS, b'\x00')
          sent += 1
          next_st += status_every
      except Exception:
        send_err += 1  # PandaSpiNackResponse once the panda's TX queue is full
      for addr, dat, bus in p.can_recv():
        if bus != 1:
          continue
        d = bytes(dat)
        if addr == fb.CANID_HEARTBEAT:
          hb.append(fb.parse_heartbeat(d))
        elif addr == fb.CANID_STATUS and d[0] == 0:
          status.append(d)
        elif addr == fb.CANID_CMD_ACK:
          acks.append(d)
      time.sleep(1.0 / burst_hz if burst_hz else 0.01)
    h1 = p.can_health(1)
    last_hb = hb[-1] if hb else None
    print(f"[{label}] {secs}s: box hb {len(hb)} (rate code {getattr(last_hb, 'data_rate', None)}), "
          f"GET_STATUS sent {sent}, STATUS rx {len(status)}, ACK rx {len(acks)}, send errors {send_err}")
    if status:
      s = status[-1]
      print(f"   box STATUS: rate code {s[19]} tec {s[22]} rec {s[23]} flags 0x{s[24]:02x}")
    print(f"   panda bus1: data speed {h1['can_data_speed']} canfd {h1['canfd_enabled']} brs {h1['brs_enabled']} "
          f"rx +{h1['total_rx_cnt'] - h0['total_rx_cnt']} tx +{h1['total_tx_cnt'] - h0['total_tx_cnt']} "
          f"err +{h1['total_error_cnt'] - h0['total_error_cnt']} tec {h1['transmit_error_cnt']} "
          f"rec {h1['receive_error_cnt']} lec {h1['last_error']} dlec {h1['last_data_error']}", flush=True)

  try:
    phase("2M baseline", 30)
    phase("2M burst 50/s", 10, burst_hz=50)
    cmd(CMD_SET_DATA_RATE, b'\x01')
    t0, ack = time.monotonic(), None
    while time.monotonic() - t0 < 1.0 and ack is None:
      for addr, dat, bus in p.can_recv():
        if bus == 1 and addr == fb.CANID_CMD_ACK and bytes(dat)[0] == CMD_SET_DATA_RATE:
          ack = bytes(dat)
      time.sleep(0.005)
    print("SET_DATA_RATE 1 ack:", ack.hex() if ack else None, flush=True)
    p.set_can_data_speed_kbps(1, 5000)
    phase("5M soak", 120)
    phase("5M burst 50/s", 10, burst_hz=50)
  finally:
    # The box falls back to 2M by itself (no BRS frame within 3 s, or comma silent 1 s); the panda doesn't.
    try:
      cmd(CMD_SET_DATA_RATE, b'\x00')
    except Exception:
      pass
    time.sleep(0.2)
    p.set_can_data_speed_kbps(1, 2000)
    time.sleep(1.5)
    p.can_recv()
    phase("2M after", 10)
    p.set_obd(False)
    p.set_safety_mode(CarParams.SafetyModel.silent)


if __name__ == "__main__":
  main()
