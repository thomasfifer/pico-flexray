#!/usr/bin/env python3
"""On-comma 5M test through the real Volvo FlexRay-box safety mode (not allOutput). Needs StarPilot with the 5M
panda firmware (panda TDC) and opendbc's flexray_box.py; run via comma_box.sh's pattern or:
  sudo systemctl stop comma; pkill -f selfdrive.pandad; pkill -x pandad
  cd /data/openpilot && PYTHONPATH=/data/openpilot:/data/openpilot/opendbc_repo /usr/local/venv/bin/python comma_5m_check.py
  sudo systemctl start comma
2026-12-12, car off: 435/435 STATUS at 5M, 0 errors; box fallback heartbeat 0.71 s after the comma went quiet.


Checks: box-mode OBD routing, panda safety allowing SET_DATA_RATE / GET_INVENTORY / GET_STATUS, the 5M link
(panda TDC firmware) under a STATUS burst, and the box's fallback heartbeat (rate code 0) when the comma goes
quiet, which is what pandad's RateFollower reverts on. Run with openpilot stopped.
"""
import time

from panda import Panda
from opendbc.car.structs import CarParams
from opendbc.car import flexray_box as fb

BUS = 1


def main():
  p = Panda()
  print("panda fw:", p.get_version())
  p.set_power_save(0)  # car off: pandad left power save on, and every can_init (data speed change) re-applies it
  p.set_safety_mode(CarParams.SafetyModel.volvo, 16)  # VolvoSafetyFlags.FLEXRAY_BOX: also routes bus 1 to OBD
  # A car safety mode drops to SILENT after 2 s without the host heartbeat (pandad sends it in real use)
  last_phb = [0.0]

  def panda_hb():
    if time.monotonic() - last_phb[0] > 0.25:
      last_phb[0] = time.monotonic()
      p.send_heartbeat(engaged=False)
  p.set_can_data_speed_kbps(BUS, 2000)
  time.sleep(0.3)
  p.can_recv()
  seq = [0]
  hcount = [0]
  last_hb = [None]

  def drain(dur, want=None):
    """Collect bus-1 frames for dur seconds; returns list of (addr, data)."""
    out = []
    end = time.monotonic() + dur
    while time.monotonic() < end:
      panda_hb()
      for addr, dat, bus in p.can_recv():
        if bus != BUS:
          continue
        dat = bytes(dat)
        if addr == fb.CANID_HEARTBEAT:
          hb = fb.parse_heartbeat(dat)
          if hb:
            last_hb[0] = hb
        out.append((addr, dat))
      time.sleep(0.002)
    return out

  def host_hb():
    hcount[0] = (hcount[0] + 1) & 0xFF
    p.can_send(fb.CANID_HOST_HEARTBEAT, bytes([hcount[0]]) + bytes(11), BUS, fd=True)

  def cmd(c, args=b'', wait=0.5):
    seq[0] = (seq[0] + 1) & 0xFF
    s = seq[0]
    p.can_send(fb.CANID_CMD, fb.build_cmd(c, s, args), BUS, fd=True)
    frames = []
    end = time.monotonic() + wait
    while time.monotonic() < end:
      new = drain(0.02)
      frames += new
      for addr, dat in new:
        if addr == fb.CANID_CMD_ACK and dat[0] == c and dat[1] == s:
          return fb.parse_cmd_ack(dat), frames
    return None, frames

  def health(tag):
    h = p.can_health(BUS)
    print(f"  [{tag}] panda bus1: data_speed={h['can_data_speed']} tec={h['transmit_error_cnt']} rec={h['receive_error_cnt']} "
          f"total_tx={h['total_tx_cnt']} total_rx={h['total_rx_cnt']} errors={h['total_error_cnt']} canfd={h['canfd_enabled']} brs={h['brs_enabled']}")

  drain(1.0)
  print("heartbeat:", last_hb[0])
  assert last_hb[0] is not None, "no box heartbeat in volvo box mode (OBD routing?)"
  health("start")

  ack, _ = cmd(fb.CMD_GET_INVENTORY, bytes([0, 0, 0]))
  print("GET_INVENTORY through safety:", ack)

  # 5M handshake, as card + pandad do it
  ack, _ = cmd(fb.CMD_SET_DATA_RATE, bytes([fb.DATA_RATE_5M]))
  print("SET_DATA_RATE 5M through safety:", ack)
  assert ack and ack.status == 0
  p.set_can_data_speed_kbps(BUS, 5000)
  t0 = time.monotonic()
  while time.monotonic() - t0 < 2.0:
    host_hb()
    drain(0.1)
  print("heartbeat at 5M:", last_hb[0])
  health("5M after switch")

  # soak + burst at 5M: host heartbeat 10 Hz, GET_STATUS 50/s for 10 s
  sent = got = 0
  t0 = time.monotonic()
  next_hb = t0
  while time.monotonic() - t0 < 10.0:
    if time.monotonic() >= next_hb:
      host_hb()
      next_hb += 0.1
    seq[0] = (seq[0] + 1) & 0xFF
    p.can_send(fb.CANID_CMD, fb.build_cmd(fb.CMD_GET_STATUS, seq[0], b'\x00'), BUS, fd=True)
    sent += 1
    got += sum(1 for a, d in drain(0.02) if a == fb.CANID_STATUS and len(d) == 64)
  got += sum(1 for a, d in drain(0.3) if a == fb.CANID_STATUS and len(d) == 64)
  print(f"5M burst: {sent} GET_STATUS sent, {got} STATUS received; heartbeat rate code {last_hb[0].data_rate}")
  health("5M burst")

  # go quiet: the box must fall back to 2M on its own and say so in a (classic) heartbeat the panda reads at 5M
  t0 = time.monotonic()
  fell_back = None
  while time.monotonic() - t0 < 4.0:
    drain(0.05)
    if last_hb[0] and last_hb[0].data_rate == 0:
      fell_back = time.monotonic() - t0
      break
  print(f"comma quiet: box reported 2M after {fell_back:.2f} s" if fell_back else "comma quiet: NO fallback heartbeat seen")
  p.set_can_data_speed_kbps(BUS, 2000)
  for _ in range(10):
    host_hb()
    drain(0.1)
  ack, _ = cmd(fb.CMD_GET_STATUS, b'\x00')
  print("back at 2M, GET_STATUS:", "OK" if ack and ack.status == 0 else ack)
  health("end")
  p.set_safety_mode(CarParams.SafetyModel.noOutput)


if __name__ == '__main__':
  main()
