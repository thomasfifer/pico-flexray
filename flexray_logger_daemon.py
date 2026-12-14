#!/usr/bin/env python3
"""
Pi service: log the harness box's FlexRay USB stream whenever the "log" jumper is fitted AND the box is
plugged in. Removing either stops the current file; fitting/plugging both again starts a new one.

Jumper: physical pin 40 (GPIO21) to pin 39 (GND), the last two pins on the header. GPIO21 uses the internal
pull-up, so jumpered = low = log. Files: /home/pi/frlog/flexray_YYYYmmdd_HHMMSS.frlog (see
flexray_usb_logger.py for the format and the stats/csv converters). While recording, the green ACT LED shows a
heartbeat. Runs as root via flexray-logger.service; files are chowned to the owner of the output directory.

Options (environment, set in the service file): FRLOG_DIR, FRLOG_GPIO (BCM number, default 21),
FRLOG_GPIOCHIP (default /dev/gpiochip0).
"""
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from flexray_usb_logger import Recorder, find_box  # noqa: E402

OUT_DIR = os.environ.get('FRLOG_DIR', '/home/pi/frlog')
GPIO = int(os.environ.get('FRLOG_GPIO', '21'))
CHIP = os.environ.get('FRLOG_GPIOCHIP', '/dev/gpiochip0')
POLL_S = 0.25
DEBOUNCE_SAMPLES = 4          # 1 s of agreement before acting on a jumper change
LED = '/sys/class/leds/ACT/trigger'


class Jumper:
  def __init__(self):
    import gpiod
    from gpiod.line import Bias, Direction, Value
    self.Value = Value
    self.req = gpiod.request_lines(CHIP, consumer='flexray-logger', config={
      GPIO: gpiod.LineSettings(direction=Direction.INPUT, bias=Bias.PULL_UP)})
    self.state = self._raw()
    self.count = 0

  def _raw(self):
    return self.req.get_value(GPIO) == self.Value.INACTIVE   # pulled to GND = fitted

  def fitted(self):
    raw = self._raw()
    if raw == self.state:
      self.count = 0
    else:
      self.count += 1
      if self.count >= DEBOUNCE_SAMPLES:
        self.state, self.count = raw, 0
    return self.state


def set_led(trigger):
  for t in ([trigger] if trigger != 'heartbeat' else ['heartbeat', 'timer']):
    try:
      with open(LED, 'w') as f:
        f.write(t)
      return
    except OSError:
      continue


def out_owner():
  try:
    st = os.stat(OUT_DIR)
    return st.st_uid, st.st_gid
  except OSError:
    return None


def main():
  os.makedirs(OUT_DIR, exist_ok=True)
  if os.geteuid() == 0 and out_owner() == (0, 0) and OUT_DIR.startswith('/home/pi'):
    os.chown(OUT_DIR, 1000, 1000)
  jumper = Jumper()
  stop = threading.Event()
  signal.signal(signal.SIGTERM, lambda *_: stop.set())
  signal.signal(signal.SIGINT, lambda *_: stop.set())
  print(f"flexray-logger: GPIO{GPIO} jumper to GND + harness box (3801:ddcc) -> logging to {OUT_DIR}", flush=True)

  rec = None
  last_state = None
  while not stop.is_set():
    fitted = jumper.fitted()
    box = find_box() if fitted else None
    state = (fitted, box is not None)
    if state != last_state:
      print(f"jumper {'fitted' if fitted else 'removed'}, box {'present' if box is not None else 'absent'}", flush=True)
      last_state = state

    if rec is not None and (not fitted or not rec.alive()):
      reason = 'jumper removed' if not fitted else 'box unplugged or reset'
      print(f"stopping: {reason}", flush=True)
      rec.stop()
      rec = None
      set_led('mmc0')
      last_state = None
      time.sleep(1.0)   # let USB settle after an unplug/reset before looking again
      continue

    if rec is None and fitted and box is not None:
      try:
        rec = Recorder(box, OUT_DIR, owner=out_owner())
        rec.start()
        set_led('heartbeat')
      except Exception as e:  # e.g. the box re-enumerating right now
        print(f"could not start recording: {e!r}", flush=True)
        rec = None
        time.sleep(1.0)
    stop.wait(POLL_S)

  if rec is not None:
    rec.stop()
  set_led('mmc0')
  print("flexray-logger: exiting", flush=True)


if __name__ == '__main__':
  main()
