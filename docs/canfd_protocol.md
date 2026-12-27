# Harness box ↔ comma CAN-FD protocol

This is the link between the Flexray harness box and the comma. It runs on **panda bus 1**.

Sources of truth: `src/canfd_protocol.h` (firmware) and `tools/harness_box_protocol.py` (host).
All multi-byte integers are **little-endian**.

## Physical layer

- 500 kbit/s nominal, 80% sample point. Data phase is **2 Mbit/s at boot**, 80%
  sample point (panda defaults). 5 Mbit/s (75% sample point) is available after
  negotiation; see "Data rate negotiation".
- **The box transmits one-shot** (no automatic retransmission) until it has
  heard from the comma in the last second. A panda in silent / bus-monitoring
  mode never ACKs, and one-shot frames are still received in that mode. Once
  the comma is active on the bus, the box switches to normal retransmitting TX.

## ID map

| ID | Type | Direction | Name |
|---|---|---|---|
| `0x001`–`0x7FF` | 11-bit | comma → box | **Injection payload**: ID = a channel's `payload_id` (by default its target_id, so ID N = payload for FlexRay frame N) |
| `0x00080000`–`0x000FFFFF` | 29-bit | box → comma | **Forwarded FlexRay frame**, single CAN-FD frame |
| `0x00100000`–`0x0017FFFF` | 29-bit | box → comma | **Forwarded FlexRay frame**, segmented (payload > 64 bytes) |
| `0x1FFFF000` | 29-bit | box → comma | **HEARTBEAT** (frozen) |
| `0x1FFFF001` | 29-bit | box → comma | STATUS |
| `0x1FFFF002` | 29-bit | box → comma | LOG (console log stream; development and testing only) |
| `0x1FFFF003` | 29-bit | box → comma | INVENTORY (on `GET_INVENTORY`) |
| `0x1FFFF010` | 29-bit | comma → box | CMD |
| `0x1FFFF011` | 29-bit | box → comma | CMD_ACK |
| `0x1FFFF012` | 29-bit | comma → box | HOST_HEARTBEAT |
| `0x1FFFF020` | 29-bit | comma → box | OTA_CTRL (frozen) |
| `0x1FFFF021` | 29-bit | comma → box | OTA_DATA (frozen) |
| `0x1FFFF022` | 29-bit | box → comma | OTA_ACK (frozen) |

**Compatibility contract:** the HEARTBEAT and OTA_* layouts never change. Any
comma build can therefore identify any box and reflash it. Everything else is
versioned by the control protocol version (heartbeat byte 0). A different
**major** version means "update the box before using it".

## HEARTBEAT `0x1FFFF000`

The box sends this from the moment the TCAN4550 is up, in every mode: **every
100 ms until it has heard from the comma** (any frame in the last second, the same
test as heartbeat flag b7), then **once per second**. The fast rate lets a comma
that is still fingerprinting (panda silent, nothing sent on bus 1) see several
beats in a short window; the box returns to it whenever the comma goes quiet.
It is a **classic CAN frame of 8 bytes**, readable by a panda with any bus
config. The layout is frozen; the rate is not part of the frozen contract.

| Byte | Meaning |
|---|---|
| 0 | control protocol version: `major << 4 \| minor` (currently `0x14`; minor 3 = schema v3 channels, STATUS pages 3–4; minor 4 = SUBSCRIBE strides) |
| 1–3 | firmware version major, minor, patch |
| 4 | hardware ID (`0x01` = Polestar harness box v1) |
| 5 | flags: b0 relay in MITM · b1 injector enabled · b2 FlexRay activity seen on vehicle-side receiver (FR2) · b3 activity on ECU-side receiver (FR1) · b4 running an unconfirmed (TBYB) image · b5 **bypass latched, waiting for `ENTER_MITM`** · b6 forwarding mode is ALL · b7 comma considered alive |
| 6 | low nibble: rolling counter · high nibble: current data-rate code (0 = 2M, 1 = 5M) |
| 7 | CRC-8/SAE-J1850 over bytes 0–6 (poly 0x1D, init 0xFF, xorout 0xFF; check value for "123456789" is 0x4B) |

**Detection:** a frame on bus 1 with ID `0x1FFFF000`, length 8 and a valid
CRC means a FlexRay harness box is present, so the comma switches to FlexRay
mode. With no such frame, it keeps assuming the front_1 CAN bus is on bus 1.

**Reset detection:** the counter restarting (a jump other than +1; note it
wraps every 1.6 s at the fast rate), or the data-rate code reading 0
after a negotiated 5M, means the box rebooted. The comma then re-sends
SUBSCRIBE (if it uses one), redoes the rate handshake, and sends `ENTER_MITM`
when appropriate.

## HOST_HEARTBEAT `0x1FFFF012` (comma → box)

Send about every 100 ms. The content is free; 12 bytes as CAN-FD with BRS is
recommended, because only a BRS frame confirms a data-rate switch.
- Injection is allowed only while HOST_HEARTBEAT is fresh (300 ms). If it stops,
  the box disables the injector. Re-enabling needs a new `INJECTOR_ENABLE`.
- After a CAN OTA, the new image confirms itself only after it has heard from
  the comma. Otherwise it rolls back.

## Mirrored injection payloads (11-bit ID N)

Send the full desired payload for FlexRay frame N, using any valid CAN-FD
length up to 64. The box sends it as the whole frame N (its own header, this
payload, a new frame CRC) in place of the next genuine occurrence that matches
the channel's cycle and gate (`CHANNEL_CONFIGURE`). Details:
- The payload is for the next matching cycle after the genuine frame N the box
  last received, which is the one the host built it from. It is used at most
  once and only in that cycle: late or early, it is dropped, never sent in a
  later cycle where its contents (e.g. an alive counter) would be stale.
- Bytes past the payload's length, up to the genuine frame's length, are taken
  from that genuine frame.
- It is armed at the end of the channel's trigger frame (the frame in the slot
  before N) and sent when the forwarder next relays a frame from N's side,
  which is N. If that hasn't started within 1 ms, it is withdrawn.
- Nothing is injected unless the box is in MITM, the injector is enabled,
  HOST_HEARTBEAT is fresh, and genuine frame N was seen in the last 100 ms.
- The CAN ID is the channel's `payload_id`. For a schema v2 channel that is
  target_id N, as above. A payload on an ID that is no channel's `payload_id`
  is ignored.

### Multi-phase channels

A multiplexed frame whose content depends on the cycle can have one channel per
phase. Example, frame 32 (trigger 31):

| Phase | Cycles | cycle_mask / cycle_base | payload_id |
|---|---|---|---|
| A | cycle % 8 == 2 (25 Hz) | `0x07` / `2` | `0x020` (v2 default) or any free ID |
| B | cycle % 4 == 1 (50 Hz: cycles 1, 5 mod 8) | `0x03` / `1` | e.g. `0x7E1` |

- Channels may share a target_id (and trigger_id) only if their cycle sets
  are disjoint. Sets `{c : c & m == b}` meet iff `(b1 ^ b2) & m1 & m2 == 0`;
  a configure that would meet an existing channel on the same target is
  BAD_ARG (reason 2).
- Each channel has its **own** payload slot, cached genuine frame, arm state
  and counters. It caches the genuine frame only from its own cycles (so
  padding bytes and the gate come from the same phase). A payload is placed
  in the next cycle of **that channel's** set after the genuine frame of that
  set the box last received, and used once. It can never go out in another
  channel's cycle, even if both payloads arrive in the same host cycle. If a
  channel has no fresh payload, its cycles relay the genuine frame.
- **Payload deadline:** the payload must be in the box (received and processed)
  before the **end of the trigger frame in the target cycle**. Allow for core0
  receive latency (one main-loop pass; it hasn't been measured on hardware yet,
  so keep ≥ 1 ms of margin). In practice: within ~20 ms (phase B) or ~40 ms
  (phase A) of the end of the genuine frame it was built from.
  Late payloads are not sent in a later cycle *of that occurrence*. But a payload
  that arrives **after the next genuine frame of its phase** counts as built from
  that newer frame, and is placed one occurrence later. Send exactly one payload per
  received genuine frame of the phase, keyed off the forwarded frame's cycle.
  Two payloads before one trigger: the second replaces the first (page 4
  `payload_overwritten`).
- Back-to-back cycles (cycle 1 phase B, cycle 2 phase A, 5 ms apart) need no
  special handling: the channels share no state. The only shared resource is the
  forwarder toward one side. A channel won't arm while another channel's frame
  is still queued toward the same side (counted as `not_armed`), which can't
  happen with 5 ms spacing (a frame is sent or withdrawn within ~1.2 ms).
- `SUBSCRIBE` needs no change: entries with the same frame_id and different
  cycle_mask/base are independent (a frame is forwarded if any entry matches),
  and forwarded frames, including injected src = 2 copies, carry the cycle in
  their ID.

## Forwarded FlexRay frames (box → comma)

`ID = tag << 19 | source << 17 | frame_id << 6 | cycle_count`

- **tag:** `0x001` = single frame; `0x002` = segmented.
- **source:** 0 = vehicle side (FR2, J4) · 1 = ECU side (FR1, J3) · 2 = the
  frame the box itself injected · 3 = received in bypass. In bypass the bus is
  bridged, so the side is unknown.
- **Single frame:** data = raw FlexRay payload, zero-padded to the next CAN-FD
  length. FlexRay payload length is fixed per slot by the cluster config, so the
  DBC knows the real length.
- **Segmented (payload > 64 bytes):** byte 0 = `seg_index << 4 | seg_count`,
  followed by up to 63 payload bytes. Segments are sent back-to-back, all or
  nothing.
- Frames with a bad header or frame CRC, and null frames, are not forwarded.
- While injecting, both the genuine frame (source 0/1) and the injected copy
  (source 2) are forwarded.
- Default: nothing is forwarded until the comma sends `SUBSCRIBE` (build flag
  `FORWARD_DEFAULT_ALL`, default OFF; set ON to forward everything from boot).
  A `SUBSCRIBE` command always overrides this at runtime. Subscriptions
  are not persisted across box reboots.
- Forwarding pauses during an OTA session, and after a bus-off until the comma
  is heard again.

## CMD `0x1FFFF010` / CMD_ACK `0x1FFFF011`

- CMD format: `[proto_ver][cmd][seq][arg_len][args...]`
- CMD_ACK format: `[cmd][seq][status][reply...]`

Status codes: 0 OK · 1 BAD_VERSION (major mismatch) · 2 BAD_LENGTH · 3
UNKNOWN_CMD · 4 BAD_ARG · 5 REFUSED · 6 BUSY · 7 NO_SPACE.

| cmd | Name | Args | Notes |
|---|---|---|---|
| 0x01 | GET_STATUS | `[page]` (0–4) | Replies with one 64-byte STATUS frame **before** the ACK |
| 0x02 | INJECTOR_ENABLE | `[0/1]` | Enabling is REFUSED unless in MITM with a fresh HOST_HEARTBEAT |
| 0x03 | CHANNEL_CONFIGURE | `[schema_ver][field_len][fields]` | `u16 target_id, u16 trigger_id, u8 source_mask (0x08 = FR1, 0x04 = FR2), u8 direction (0 = inject toward FR1/ECU, 1 = toward FR2/vehicle), u8 cycle_mask, u8 cycle_base, u8 gate_enabled, u8 gate_byte_offset, u8 gate_mask, u8 gate_expect, u16 payload_id`. trigger_id is the frame in the slot before target_id, in the same cycle; no frame may arrive from source_mask's side between them. Extra trailing bytes are ignored. Only source FR1 with direction 1, or source FR2 with direction 0, is valid (the injected frame replaces the relay toward the other side); that, trigger_id == target_id, or a cycle_base outside cycle_mask is BAD_ARG. NO_SPACE if all 4 channels are in use. **Reply** (OK / BAD_ARG / NO_SPACE): `[channel index or 0xFF][reason]` |
| 0x04 | CHANNEL_UNCONFIGURE | `u16 id` | Removes the channel whose payload_id == id; if there is none, every channel whose target_id == id (for v2 channels both are the target_id, as before). `reply[0]` = channels removed |
| 0x05 | SUBSCRIBE | `[mode][count][count × {u16 frame_id, u8 cycle_mask, u8 cycle_base}]` | Modes: 0 none · 1 all · 2 replace list · 3 append to list. Up to 14 entries per message, 64 in total. Since protocol minor 4, `cycle_mask` bit 7 (`SUB_STRIDE_FLAG`) makes an entry forward every Nth received occurrence of the frame, N = `cycle_base` (1–255), whatever the cycle: an N that doesn't divide the frame's occurrences in 64 cycles (e.g. 17) walks through all of its cycles in turn, at a steady rate |
| 0x06 | ENTER_MITM | — | Runs the self-check, then splits the bus. REFUSED with `reply[0]` = failed self-check bits (b0 TCAN, b1 FR1 ERRN, b2 FR2 ERRN, b3 core1, b4 forwarder). BUSY during OTA or while the image is unconfirmed. Clears the inventory when it succeeds |
| 0x07 | ENTER_BYPASS | — | Latched bypass; also disables the injector and clears the inventory |
| 0x08 | SET_DATA_RATE | `[code]` (0 = 2M, 1 = 5M) | See below |
| 0x09 | REBOOT | `[0x5A]` | The box comes back in bypass (a non-power-on reset) |
| 0x0A | SET_LOG | `[level]` | 0 off · 1 stream the console log · 2 also emit verbose debug messages (per-command, TX-mode and per-OTA-sector lines; stats every 1 s). `reply[0]` = level now in effect. See "LOG stream" |
| 0x0B | GET_INVENTORY | `[source][u16 start_id]` | Source 0 vehicle/FR2 · 1 ECU/FR1 · 3 bypass. Replies with up to 8 INVENTORY frames **before** the ACK; `reply` = `[u16 next_start_id][u16 total_ids]`, next_start_id 0 = done. BUSY if the reply queue can't take a full page (retry). See "INVENTORY" |

### CHANNEL_CONFIGURE

`args = [0x30][14][fields]`, all little-endian:

| Field bytes | Field |
|---|---|
| 0–1 | `u16 target_id` |
| 2–3 | `u16 trigger_id` |
| 4 | `u8 source_mask` (0x08 = FR1, 0x04 = FR2) |
| 5 | `u8 direction` (0 = toward FR1/ECU, 1 = toward FR2/vehicle) |
| 6 | `u8 cycle_mask` |
| 7 | `u8 cycle_base` (must be a subset of `cycle_mask & 0x3F`) |
| 8 | `u8 gate_enabled` |
| 9 | `u8 gate_byte_offset` |
| 10 | `u8 gate_mask` |
| 11 | `u8 gate_expect` |
| 12–13 | `u16 payload_id`: the 11-bit CAN ID (1–0x7FF) this channel's payloads arrive on; 0 = target_id |

Bytes past 14 are ignored.

Channels are keyed by `payload_id`:
- Same payload_id **and** target_id as an existing channel: reconfigure it in
  place. This drops its cached genuine frame and pending payload.
- payload_id already used by a channel on **another** target: BAD_ARG, reason 3.
- payload_id equal to another target's target_id, or target_id equal to
  another target's channel's payload_id: BAD_ARG, reason 3. Such an ID already
  stands for another frame's channels, so payload routing and `UNCONFIGURE`
  would be ambiguous. The box uses no other 11-bit IDs; its own control IDs are
  all 29-bit.
- Same target_id as another channel with an intersecting cycle set: BAD_ARG,
  reason 2.

Reply after the status: `[channel index (0–3), 0xFF on failure][reason]`. Reasons:
0 OK · 1 invalid field (route, IDs, cycle_base outside cycle_mask, gate offset)
· 2 cycle sets overlap · 3 ID in use · 4 no free channel (status NO_SPACE).

## Relay / MITM behaviour

- **Power-on reset:** a self-check (TCAN, core1, forwarder) runs. If it passes,
  the box enters MITM as a **pure relay** with the injector off. The ERRN lines
  only count while FlexRay traffic is present, so booting with the car asleep
  (the normal case) is fine.
- **Any other reset** (watchdog, software reboot, post-OTA, TBYB rollback) or a
  failed self-check: **bypass until the bus is quiet**, then re-arm (below).
  Heartbeat b5 is set and STATUS page 0 has the reason.
- **Fault in MITM while the bus is awake:** bypass for the rest of that drive.
  Faults: ERRN held low for 500 ms, core1 stall, or one side silent while the
  other is active (1 s once both sides have been active, 5 s if a side never
  joins). Both sides going quiet together is the bus falling asleep, not a fault.
- **Re-arm:** once both sides have been quiet for 10 s (car asleep), a latched
  bypass returns to MITM if the self-check passes, so the relays only switch with
  no traffic. After 3 drives in a row that end in a fault, the box stays in bypass
  until the next power-on reset. `ENTER_BYPASS` (commanded) and OTA bypass are
  never re-armed automatically; `ENTER_MITM` still works at any time.
- **In bypass** the box never transmits on FlexRay; its receivers keep
  listening, and forwarding continues with source = 3.

## Data rate negotiation

1. The box boots at 2M. The heartbeat reports the current rate code.
2. The comma (pandad, FlexRay mode only) sends `SET_DATA_RATE 1`. It gets the
   ACK at 2M, and the box then switches.
3. The comma calls `set_data_speed_kbps(1, 5000)` (panda control request `0xf9`)
   and keeps sending HOST_HEARTBEAT as CAN-FD with BRS.
4. The box needs a BRS frame from the comma within 3 s. Otherwise it drops back
   to 2M by itself. It also drops back on bus-off, and whenever the comma has
   been silent for 1 s.
5. A box reboot always returns it to 2M. Redo the handshake when the heartbeat
   shows rate code 0.


## STATUS `0x1FFFF001` (64 bytes, byte 0 = page)

**Page 0:**

| Bytes | Field |
|---|---|
| 1 | proto version |
| 2–4 | fw version |
| 5 | hw id |
| 6–9 | git hash (u32) |
| 10–13 | RP2350 POWMAN CHIP_RESET snapshot |
| 14 | in MITM |
| 15 | bypass reason (0 none · 1 booting · 2 non-power-on reset · 3 self-check failed · 4 FR1 ERRN fault · 5 FR2 ERRN fault · 6 core1 stall · 7 commanded · 8 OTA · 9 one side silent) |
| 16 | last self-check fail bits |
| 17 | boot partition (int8) |
| 18 | flags: b0 TBYB pending · b1 last OTA rolled back · b2 OTA session · b3 FR1 ERRN ok · b4 FR2 ERRN ok · b5 TCAN ok · b6 injector · b7 comma alive |
| 19 | data rate code |
| 20 | forward mode (0 none · 1 all · 2 list) |
| 21 | subscription count |
| 22 | TEC |
| 23 | REC |
| 24 | b0 error passive · b1 bus-off · b2 auto-retransmit · b3 forwarding paused |
| 25 | LEC \| DLEC << 4 |
| 26–29 | uptime (s) |
| 30–33 | bus-off count |
| 34–37 | SPI errors |
| 38–41 | forwarded |
| 42–45 | forward drops (TX FIFO full) |
| 46–49 | RX lost |
| 50–53 | rate fallbacks |
| 54–57 | commands |
| 58–61 | CAN RX count |
| 62 | log stream level (0 = off) |

**Page 1:**

| Bytes | Field |
|---|---|
| 4–7 | valid FlexRay frames |
| 8–11 | parse failures |
| 12–15 | mirrored payloads received |
| 16–19 | null frames |
| 20–23 | injected frames forwarded |
| 24–63 | 4 × 10 bytes per injection channel: `u16 target_id, u8 configured, u8 stale (saturates at 255), u32 inject_fire, u16 not_armed (low 16 bits)`. stale counts payloads dropped because they were for another cycle or too old |

**Page 2** (channels 0–1 in full; **page 3**: channels 2–3, same layout):

| Bytes | Field |
|---|---|
| 4–31 | channel 0: `u16 target_id, u16 trigger_id, u32 trigger, u32 full_match, u32 not_armed, u32 stale, u32 aborted, u32 inject_fire` |
| 32–59 | channel 1, same layout |

- **trigger:** trigger frames seen (header CRC good). **full_match:** of those, in a target cycle with the injector on.
- **not_armed:** no genuine target in the last 100 ms, gate closed, no new payload, or another channel's frame still queued toward the same side. **stale:** a payload, but for another cycle or too old.
- **aborted:** armed, but the forwarder never started sending it within 1 ms (withdrawn). **inject_fire:** frames handed to the forwarder.

**Page 4** (channel table; firmware ≥ 0.4.0). 4 × 15 bytes from byte 4, channel i at `4 + 15·i`:

| Entry bytes | Field |
|---|---|
| 0–1 | `u16 payload_id` |
| 2–3 | `u16 target_id` |
| 4 | `u8 cycle_mask` |
| 5 | `u8 cycle_base` |
| 6 | flags: b0 configured · b1 source FR1 (else FR2) · b2 direction toward FR2 (else FR1) · b3 gate enabled |
| 7–10 | `u32 payload_rx`: payloads accepted on payload_id |
| 11–12 | `u16 payload_overwritten` (low 16 bits): accepted while the previous payload was still unclaimed (the earlier one was dropped) |
| 13–14 | `u16 payload_rejected` (low 16 bits): received on payload_id but refused (no genuine frame seen in the channel's cycles yet, or longer than 254 bytes) |

The channel index matches pages 1–3 and the CHANNEL_CONFIGURE reply. To tell
phase A from phase B, match pages 1–3 entries to page 4's payload_id /
cycle_mask / cycle_base by index. The per-channel injected count is
`inject_fire` (pages 1–3). Dropped payloads are `stale` (pages 1–3) plus
`payload_overwritten` (page 4).

## INVENTORY `0x1FFFF003` (box → comma, on `GET_INVENTORY`)

Which FlexRay frame IDs the box has received, per receiver, with the cycles
they occurred in. It says whether a frame exists, on which side and in which
cycles; it doesn't carry payloads.

- The box records every valid frame, **null frames included**, before the
  subscription filter. In MITM, frames go under the side that received them
  (0 vehicle/FR2, 1 ECU/FR1). In bypass the halves are bridged, so they go
  under 3 (bypass).
- Up to 255 frame IDs per source. Further IDs set the "table full" flag.
- Cleared at reset and by a successful `ENTER_MITM` or `ENTER_BYPASS`;
  automatic relay changes (faults, re-arm) keep it, since the buckets already
  separate the sources.
- The box never sends it unprompted.

Frame (64 bytes): `[source][flags][count]`, then `count` (≤ 3) entries of 20
bytes, in ascending frame ID order. Header flags: b0 last page, b1 table full.

| Entry bytes | Content |
|---|---|
| 0–1 | `u16 frame_id` |
| 2 | payload length in 16-bit words (last data frame seen) |
| 3 | flags: b0 the data-frame length changed |
| 4–11 | `u64` data cycles: bit n = a non-null frame was seen in cycle n |
| 12–19 | `u64` null cycles: bit n = a null frame was seen in cycle n |

Paging: start with `start_id` 0 and repeat with the ACK's `next_start_id`
until it's 0. Each call covers up to 24 IDs.

## LOG stream `0x1FFFF002` (box → comma; development and testing only)

This stream is enabled with `SET_LOG` (level 1 or 2). It is meant for the
bench and for test drives with the comma-side lockout off; **the comma must
not enable it in normal use**.

- **Source:** everything the firmware prints on its console. An 8 KiB ring
  records the console at all times, so enabling the stream first delivers
  recent history (e.g. the boot log), then live output.
- **Frame format:** `[seq][flags][UTF-8 text …][0x00]`, sent as CAN-FD with
  BRS.
  - `seq` increments per frame, mod 256.
  - `flags` b0 = log bytes were lost (ring overflow) before this chunk.
  - The NUL ends the text; any bytes after it are CAN-FD length padding.
  - Up to 61 text bytes per frame. Chunks prefer to end at a line break and
    never split a UTF-8 character.
- **Reassembly:** concatenate the text in `seq` order. A gap in `seq` (or flag
  b0) means part of the log is missing.
- **Priority:** frames go through the low-priority TX FIFO. They never delay
  the heartbeat, CMD_ACKs or OTA_ACKs. At least 4 FIFO slots are always left
  for forwarded FlexRay traffic, and at most 2 log frames are sent per
  main-loop pass.
- **Self-protection:** the box pauses the stream during an OTA session, and
  **switches it off by itself (level 0) if it hears nothing from the comma for
  5 s**. A comma that keeps streaming must keep sending HOST_HEARTBEAT. The
  level is not persisted, so the box always boots with the stream off.

`tools/harness_box.py log [--verbose]` is a reference client.

## OTA

Updates use the RP2350's A/B partitions with TBYB rollback. The **comma must
guarantee the car is parked** before starting. On BEGIN, the box disables the
injector and drops the relay to bypass before touching flash.

OTA_CTRL `[op]...`:
- `0x01` **BEGIN**: `[u32 size][32-byte SHA-256 of the image][u8 major][u8 minor][u8 patch][u8 hw_id]`
- `0x02` **COMMIT**
- `0x03` **ABORT**

OTA_DATA: `[u32 offset][data]`
- Chunks must not cross a 4096-byte sector boundary.
- `4 + len` must be a valid CAN-FD length (60-byte chunks give 64-byte frames;
  each sector's last chunk is 16 bytes, giving a 20-byte frame).
- The image's final chunk may be padded; bytes past `size` are ignored.

OTA_ACK `[kind][status]...`:
- `0x01` BEGIN reply: `+ [u32 partition_offset][u32 partition_size][u16 4096][u8 60]`
- `0x02` COMMIT reply
- `0x03` ABORT, also sent unprompted on a 2 s session timeout (status 10)
- `0x04` PROGRESS: `+ [u32 next_expected_offset]`

OTA status codes: 0 OK · 1 BAD_STATE · 2 BAD_LENGTH · 3 HW_MISMATCH · 4
TOO_LARGE · 5 NO_PARTITION · 6 FLASH · 7 VERIFY · 8 HASH · 9 OUT_OF_ORDER · 10
TIMEOUT · 11 BUSY (box is still running an unconfirmed image).

Flow control is stop-and-wait **per sector**:
1. Send one sector's chunks in order.
2. Wait for PROGRESS with `next_expected_offset` = end of that sector. The box
   erases, programs and reads the sector back before replying.
3. On OUT_OF_ORDER or a timeout, resend the sector. Duplicates are ignored.

COMMIT writes the final partial sector and checks the SHA-256. If it matches,
the box replies OK and reboots into the new partition. The new image runs
unconfirmed (heartbeat b4) and in bypass. It confirms itself (`rom_explicit_buy`)
about 3 s after boot, once it has heard from the comma. If it never does, the
bootrom rolls back after about 16 s; STATUS page 0 then reports "last OTA rolled
back".

Every image carries its version in its IMAGE_DEF, and the bootrom picks the
higher version. **Bump at least the patch number for every image you flash over
the air.**

`tools/harness_box.py ota build/pico_flexray.bin --version X.Y.Z` is a reference
implementation.
