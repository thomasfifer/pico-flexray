### pico-flexray — Low Cost FlexRay MITM Module
<img src="./imgs/pico-flexray.png" alt="pico-flexray module" width="600"/>

A Raspberry Pi RP2350-based FlexRay man-in-the-middle (MITM) bridge that forwards frames between ECU and vehicle transceivers.

- Core features:
  - Continuous, bidirectional FlexRay frame forwarding (vehicle ↔ ECU), with a hardware fail-safe bypass relay
  - CAN-FD link to the comma (panda bus 1): heartbeat with firmware version, control commands, forwarding of all FlexRay traffic for logging, mirrored-ID injection payloads, and over-the-air (CAN-FD) firmware updates with automatic rollback -- see [`docs/canfd_protocol.md`](docs/canfd_protocol.md)
  - Generic, runtime-configured signal injection (no firmware rebuild needed per vehicle/signal) alongside the original compiled-in adjacency-trigger mechanism -- see "Generic signal injection" below
  - USB interface is Panda-compatible, with an optional CDC console on the same port (bench use)

### Target hardware: Polestar harness box

This branch targets the [Volvo/Polestar passthrough harness box](https://github.com/jericho-adler/volvo-polestar-passthrough-harness-box/tree/flexray-integration) (`flexray-integration` branch): a Seeed XIAO RP2350, two NXP TJA1082 FlexRay transceivers, a TI TCAN4550 CAN-FD controller to the comma, and a K2/K3 relay pair that bridges the FlexRay halves when de-energized. The original Pico 2 dev-board pinout (FR3/FR4, relay on GPIO 17/18, LED on GPIO 20) lives on the older branches.

| GPIO | Signal | Notes |
|---:|---|---|
| 26 / 27 / 28 | `FR1` RXD / TXEN / TXD | U5, ECU (VCU module) side, J3 |
| 6 / 5 / 3 | `FR2` RXD / TXEN / TXD | U6, vehicle harness side, J4 |
| 17 / 16 | `FR1_ERRN` / `FR2_ERRN` | transceiver error inputs (fault -> bypass) |
| 2 / 4 | `BGE` / `STBN` | shared by both transceivers |
| 7 | `FR_RLY_GATE` | K2+K3: low = bypass (bus bridged), high = MITM |
| 10 / 11 / 12 / 9 | SPI1 SCK / MOSI / MISO / CS | TCAN4550 |
| 20 / 21 | `TCAN_RST` / `TCAN_nINT` | |
| 0 / 1 | UART0 TX / RX | console (unconnected pads) |
| 25 | XIAO user LED | 1 Hz blink = MITM, 4 Hz = bypass waiting for the comma, solid = booting |

Behaviour in short: after a normal power-on and a passing self-check the box flips to MITM as a pure relay; the comma enables injection. Any other reset, a failed self-check, or a transceiver/core fault leaves it in full bypass until the comma sends `ENTER_MITM`. In bypass the box never transmits on FlexRay but keeps forwarding what it hears.

### Build and flash

Prerequisites: Raspberry Pi Pico SDK 2.2.x (env var `PICO_SDK_PATH` or the VS Code Pico extension) and `picotool` 2.x.

```bash
cmake -S . -B build -G Ninja
ninja -C build
```

Artifacts: `build/pico_flexray.uf2` (factory flashing) and `build/pico_flexray.bin` (CAN-FD OTA). The firmware version is `project(VERSION ...)` in `CMakeLists.txt`; it is reported in the heartbeat and stamped into the image for the bootrom's A/B selection, so **bump at least the patch for every image that will be flashed over the air**.

Useful options: `-DFORWARD_DEFAULT_ALL=ON` (forward all FlexRay traffic from boot; default OFF = forward nothing until the comma subscribes), `-DCANFD_MAX_DATA_RATE=0` (never negotiate above 2 Mbit/s), `-DCONSOLE_OVER_USB=OFF` (UART-only console), `-DINJECT_SPLICE_OFFSET_BYTES=N` (see below).

**Factory flash (PC, before shipping/installing):** hold BOOT on the XIAO while plugging in USB, then

```bash
python tools/factory_flash.py --uf2 build/pico_flexray.uf2 --console COM5   # or /dev/ttyACM0
```

This writes the A/B partition table (`partition_table.json`) and the first image, and confirms the image accepted itself. On USB power alone the TCAN4550 is unpowered; that's expected.

**Field updates (over CAN-FD from the comma):** `tools/harness_box.py ota build/pico_flexray.bin --version X.Y.Z` is the reference implementation; the comma confirms the car is parked first, and a bad image rolls back by itself. `tools/harness_box.py` also sniffs heartbeats/forwarded traffic and sends every control command (`status`, `mitm`, `bypass`, `injector`, `subscribe`, `rate`, `reboot`), and `log [--verbose]` streams the box's console log over CAN-FD for development and testing.

Run-time:
- USB enumerates as a vendor-specific (Panda-compatible) device with a second CDC console interface (`CONSOLE_OVER_USB=ON`, the default). The box is never on USB in a car; this is for bench work.
- The console prints the reset reason, boot partition, self-check result and periodic stats.

### Streaming with Cabana

To visualize FlexRay data using Cabana:

1. Clone the OpenPilot repository and switch to the FlexRay-enabled branch:
   ```bash
   git clone https://github.com/dynm/openpilot
   cd openpilot
   git checkout cabana-flexray
   ```

2. Set up the environment:
   ```bash
   ./tools/op.sh setup
   ```

3. Build Cabana:
   ```bash
   source .venv/bin/activate
   scons -j$(nproc) tools/cabana/cabana
   ```

4. Launch Cabana:
   ```bash
   ./tools/cabana/cabana
   ```
