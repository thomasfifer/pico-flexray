"""Host test for src/inventory.c: builds it as a shared library and decodes its frames with
harness_box_protocol.py, so the C encoder and the Python decoder are checked against each other.
Needs a host C compiler (cc); skipped without one. Run: python -m pytest tools/"""
import ctypes
import os
import shutil
import subprocess
import sys
import tempfile

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import harness_box_protocol as P  # noqa: E402

SRC = os.path.join(HERE, "..", "src")
VEH, ECU, INJ, BYP = 0, 1, 2, 3


@pytest.fixture(scope="module")
def lib():
  cc = shutil.which("cc") or shutil.which("gcc")
  if cc is None or sys.platform == "win32":
    pytest.skip("needs a host C compiler")
  out = os.path.join(tempfile.mkdtemp(), "libinventory.so")
  subprocess.check_call([cc, "-shared", "-fPIC", "-O1", "-Wall", "-Werror", "-I", SRC, "-o", out,
                         os.path.join(SRC, "inventory.c")])
  lib = ctypes.CDLL(out)
  lib.inventory_record.argtypes = [ctypes.c_uint8, ctypes.c_uint16, ctypes.c_uint8, ctypes.c_uint8, ctypes.c_bool]
  lib.inventory_count.restype = ctypes.c_uint16
  lib.inventory_build_frame.restype = ctypes.c_uint8
  lib.inventory_build_frame.argtypes = [ctypes.c_uint8, ctypes.POINTER(ctypes.c_uint16), ctypes.c_char_p]
  return lib


def dump(lib, source):
  """Pages through the bucket like GET_INVENTORY does: (entries, flags of every frame)."""
  nxt = ctypes.c_uint16(0)
  entries, flags = [], []
  for _ in range(200):
    buf = ctypes.create_string_buffer(64)
    lib.inventory_build_frame(source, ctypes.byref(nxt), buf)
    src, fl, page = P.decode_inventory(buf.raw)
    assert src == source
    entries += page
    flags.append(fl)
    if nxt.value == 0:
      assert fl & P.INVENTORY_FLAG_LAST_PAGE
      return entries, flags
    assert not fl & P.INVENTORY_FLAG_LAST_PAGE
  raise AssertionError("paging never finished")


def test_bitmaps_per_side_and_null_cycles(lib):
  lib.inventory_clear()
  for cycle in range(64):
    lib.inventory_record(VEH, 20, cycle, 16, False)
    lib.inventory_record(ECU, 30, cycle, 16, cycle % 2 == 1)   # frame 30: odd cycles are null
    if cycle % 4 == 0:
      lib.inventory_record(ECU, 10, cycle, 16, False)
  veh, _ = dump(lib, VEH)
  ecu, _ = dump(lib, ECU)
  assert [e.frame_id for e in veh] == [20]
  assert veh[0].data_cycles == (1 << 64) - 1 and veh[0].null_cycles == 0 and veh[0].len_words == 16
  assert [e.frame_id for e in ecu] == [10, 30]   # ascending ID order, not arrival order
  assert P.cycles_str(ecu[0].data_cycles) == "%4==0"
  assert P.cycles_str(ecu[1].data_cycles) == "%2==0" and P.cycles_str(ecu[1].null_cycles) == "%2==1"
  assert dump(lib, BYP)[0] == []
  assert lib.inventory_count(ECU) == 2 and lib.inventory_count(INJ) == 0
  assert not lib.inventory_source_valid(INJ)


def test_paging_covers_every_id_once(lib):
  lib.inventory_clear()
  ids = list(range(1, 2048, 37)) + [2047]
  for fid in reversed(ids):
    lib.inventory_record(VEH, fid, 5, 8, False)
  entries, flags = dump(lib, VEH)
  assert [e.frame_id for e in entries] == sorted(set(ids))
  assert all(len(entries) for entries in [entries]) and not any(f & P.INVENTORY_FLAG_TABLE_FULL for f in flags)
  # Restarting mid-way, as after a GET_INVENTORY ACK with next_start_id
  nxt = ctypes.c_uint16(1000)
  buf = ctypes.create_string_buffer(64)
  lib.inventory_build_frame(VEH, ctypes.byref(nxt), buf)
  assert P.decode_inventory(buf.raw)[2][0].frame_id == min(i for i in ids if i >= 1000)


def test_length_change_flag_and_table_full(lib):
  lib.inventory_clear()
  lib.inventory_record(VEH, 7, 0, 8, False)
  lib.inventory_record(VEH, 7, 1, 8, True)
  lib.inventory_record(VEH, 7, 1, 2, True)    # a null frame's length doesn't count
  assert not dump(lib, VEH)[0][0].length_changed
  lib.inventory_record(VEH, 7, 2, 12, False)
  e = dump(lib, VEH)[0][0]
  assert e.length_changed and e.len_words == 12

  for fid in range(1, 400):
    lib.inventory_record(ECU, fid, 0, 4, False)
  entries, flags = dump(lib, ECU)
  assert len(entries) == 255 and lib.inventory_count(ECU) == 255
  assert all(f & P.INVENTORY_FLAG_TABLE_FULL for f in flags)
  lib.inventory_clear()
  assert lib.inventory_count(ECU) == 0 and dump(lib, ECU)[0] == []
