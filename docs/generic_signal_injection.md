### Generic signal injection

Beyond passive forwarding, this firmware can splice a host-supplied payload
into a live FlexRay frame in real time, without knowing anything about the
signal's meaning. This is aimed at commanding a real vehicle from an external
controller (e.g. openpilot) rather than just observing it — **read the safety
notes below before using this on a vehicle you're driving.**

There are two independent injection mechanisms, coexisting in the same
firmware:

- **Adjacency-triggered** (`src/flexray_injector_rules.h`'s `INJECT_TRIGGERS[]`):
  arms from a separate, earlier "trigger" frame, then fires when the target
  frame's own transmission begins. Compiled-in, per-vehicle rules. Works well
  when the target's predecessor frame is a reliable, consistent trigger.
- **Generic / live-header-triggered** (this section): watches the *target*
  frame's own header live and decides in real time, with **zero vehicle-specific
  data compiled in** — every channel is configured entirely at runtime. Use
  this when a target signal doesn't have a reliable predecessor frame.

#### How it works

Up to `MAX_INJECTION_CHANNELS` (default 4, see `src/flexray_injection_channels.h`)
independent channels can be configured, each targeting one FlexRay frame ID.
For a configured channel, the firmware:
1. Watches FR1's raw byte stream live and reads a frame's header as soon as
   it's available (well before that frame's own transmission finishes).
2. Matches the header's frame ID and `cycle_count` against the channel's
   configured `target_id`/`cycle_mask`/`cycle_base`.
3. If a payload has been submitted for that channel and a gate condition
   (if configured) passes, splices it into the live frame starting at a
   fixed byte offset (`INJECT_SPLICE_OFFSET_BYTES`) and fixes up the frame's
   CRC.

The host owns the entire payload's content and meaning — multiplexing,
counters, checksums, bit-packing, everything. Firmware never parses any of
it; it only knows where to start overriding bytes. This is deliberate: it
means adding or changing a spoofed signal is a host-side (e.g. openpilot
car-interface) change, never a firmware rebuild.

**`INJECT_SPLICE_OFFSET_BYTES`** (CMake option, default `8`): the first this-many
payload bytes of an injected frame are *always* genuinely relayed from the
live bus and can never be overridden by a submitted payload — the host must
put anything it needs to control at or after this offset. This exists because
the forwarder PIO always transmits an injected buffer from position 0 with no
resume-mid-frame capability, so splicing at payload byte 0 loses the race
against the live relay almost every time; leaving a prefix untouched gives
the handoff a multi-byte-time margin instead.

```bash
cmake -B build -DINJECT_SPLICE_OFFSET_BYTES=8
```

#### Transport on the harness box: CAN-FD (primary) and USB (bench)

In a car the comma talks to the box only over CAN-FD on panda bus 1: injection
payloads are ordinary CAN frames addressed to the mirrored 11-bit FlexRay ID, and
channel configuration etc. are `CMD` frames -- see
[`docs/canfd_protocol.md`](docs/canfd_protocol.md). The USB operations below remain
for bench tooling; `0x91`/`0x92`/`0x94` now go through the same command handler as
CAN-FD (so enabling the injector over USB is likewise refused unless the box is in
MITM and has a fresh host heartbeat -- panda.py's normal heartbeat counts), and
`0x95`/`0x96` pass a raw `CMD` frame in and read its `CMD_ACK` back.

##### Transport: EP3 OUT is real panda CAN packets; everything else is a control transfer

The vendor bulk endpoints (EP3 OUT / EP1 IN) match real panda's endpoint
numbers **and** wire format exactly — `CANPACKET_HEAD_SIZE`-byte header
(`(dlc<<4)|(bus<<1)|fd`, little-endian address, XOR checksum) plus data, the
same framing `panda/python/__init__.py`'s `pack_can_buffer`/
`unpack_can_buffer` produce/consume. This means **boardd/panda.py's normal
`can_send()` works against this device unmodified**: a packet whose address
matches a configured channel's `target_id` is routed straight into
`injection_channel_submit_payload()` — submitting an override looks exactly
like sending a normal CAN message to the mirrored ID, no FlexRay-specific
protocol knowledge needed on the host's normal CAN-send path.

One consequence: since real panda's wire protocol only supports a fixed set
of DLC-coded lengths (`0,1,2,...,8,12,16,20,24,32,48,64`), a DBC message
representing a FlexRay-mirrored channel's payload must be sized to exactly
one of those — pad or trim as needed, there's no way to send an arbitrary
length like 33 bytes through this path.

Everything that *isn't* "submit a payload for a configured channel" —
channel configuration, the legacy adjacency mechanism, and a manual/debug
submit path — goes over **vendor control transfers** (control endpoint 0)
instead, so it can't collide with real CAN packet bytes on EP3. All
multi-byte integers are little-endian.

```
PANDA_FLEXRAY_CHANNEL_CONFIGURE (bRequest 0x92): Configure (or reconfigure) a channel
  data: [u8 version][u8 field_len][field_len bytes of fields]

  version: high nibble = major, low nibble = minor.
    - A major mismatch (currently must be 1) rejects the whole message.
    - Minor is informational only (logged), never blocks parsing.
  fields (major version 1, 10 bytes):
    u16 target_id       -- FlexRay frame ID to watch/inject
    u8  source_mask      -- FROM_FR1/FROM_FR2/... bitmask: which physical
                             side counts as "genuine" traffic to learn from
    u8  direction         -- INJECT_DIRECTION_TO_FR1..4: which side to send
                              the spliced copy to
    u8  cycle_mask
    u8  cycle_base        -- match when (cycle_count & cycle_mask) == cycle_base
    u8  gate_enabled       -- 0/1
    u8  gate_byte_offset   -- payload byte to check (only if gate_enabled)
    u8  gate_mask
    u8  gate_expect        -- channel only arms when
                              (last_observed_payload[gate_byte_offset] & gate_mask) == gate_expect
  If field_len is longer than 10 (a future minor version's added fields),
  the extra trailing bytes are ignored by firmware that doesn't know them.

PANDA_FLEXRAY_CHANNEL_SUBMIT (bRequest 0x93): Submit a channel's payload manually
  data: [u16 target_id][u16 len][len bytes payload]
  Manual/debug path only -- the primary path for a real openpilot
  integration is a normal CAN send on EP3 (see above), which reaches
  injection_channel_submit_payload() automatically without this op. Useful
  for bench-test tooling that doesn't want to speak the full real-panda CAN
  packet format. No schema/version. Consumed once, by the next
  genuinely-matching frame instance, then discarded. Only bytes at and after
  INJECT_SPLICE_OFFSET_BYTES are ever actually used.

PANDA_FLEXRAY_CHANNEL_UNCONFIGURE (bRequest 0x94): Remove a channel's configuration
  wValue = target_id, no data stage

PANDA_FLEXRAY_INJECTOR_ENABLE (bRequest 0x91): Enable/disable the injector (both mechanisms)
  wValue = enabled (0/1), no data stage

PANDA_FLEXRAY_INJECT_OVERRIDE (bRequest 0x90): adjacency mechanism's override push
  data: [u16 id][u8 base][u16 len][len bytes slice]
```

A channel only ever fires when: it's configured, a genuine template frame
has been observed (needed to know the real payload length and reproduce a
valid CRC), a payload has been submitted within the last 50ms
(`INJECT_OVERRIDE_TIMEOUT_US`, currently a fixed constant), and its gate
condition (if any) passes against the most recently observed genuine frame.

