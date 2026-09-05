# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

A NodeMCU v2 (ESP8266/ESP-12F) firmware that acts as a smart intercom bridge. It sits on the NA-DE V-BUS7 RS-485 intercom bus, detects doorbell rings, and exposes control via MQTT. The physical monitor remains connected and operational alongside it.

**Two-device system:**
- **NodeMCU v2** (this repo): firmware that passively listens on the RS-485 bus and injects an OPEN button press by holding the ATA2508 touch controller in reset and impersonating it as an I2C slave
- **ESP32-C6** (separate repo): runs the MQTT broker on port 1883 and advertises it over mDNS as the `_mqtt._tcp` service

Both devices join the **same home WiFi network**. The NodeMCU discovers the broker via mDNS service discovery (`_mqtt._tcp`) rather than a fixed IP, so it keeps working when the C6's router-assigned address changes. `MQTT_HOST` may also be set to a literal IP to skip discovery.

## Build System

This project uses **PlatformIO** (not Arduino IDE).

```bash
# Build
pio run

# Build and upload via USB
pio run --target upload

# Build and upload over WiFi (OTA)
pio run -e nodemcuv2_ota --target upload

# Monitor serial output
pio device monitor

# Build + upload + monitor
pio run --target upload && pio device monitor
```

The firmware version is injected at build time via `get_version.py` as `FW_VERSION` using `git describe --tags --always --dirty`.

## Secrets Setup

Credentials are **not committed**. Copy the format from the committed `secrets.ini` (which contains real values for this project) — or create it fresh:

```ini
; gitignored — do not commit

[secrets]
build_flags =
    -DWIFI_SSID=\"<home-wifi-ssid>\"
    -DWIFI_PASS=\"<home-wifi-password>\"
    -DMQTT_HOST=\"mydevice.local\"
    -DOTA_PASS=\"<ota-password>\"

; same password again, unquoted, for espota.py's --auth flag
ota_pass = <ota-password>
```

`WIFI_SSID`/`WIFI_PASS` are the home WiFi credentials. `MQTT_HOST` is either a literal broker IP or any non-IP value (e.g. `mydevice.local`) to trigger mDNS `_mqtt._tcp` discovery. `OTA_PASS` is the password `espota.py` must present to flash over WiFi; it appears twice — as a build flag the firmware compiles in, and as the plain `ota_pass` value `[env:nodemcuv2_ota]` passes to `--auth`. **Both must match.** The build will fail with a `#error` if any of the four defines are missing.

## Code Style

Formatting is enforced by `.clang-format` (LLVM base, 4-space indent, Allman braces, 100-col limit). Run before committing:

```bash
clang-format -i src/main.cpp
```

## Architecture

All firmware lives in `src/main.cpp`. Key components:

### RS-485 / V-BUS7 Protocol
- **Baud rate**: 250,000 (8N1) — exact clock division on ESP8266, 0% error
- **Bus direction**: GPIO12 (D6) controls MAX485 DE+/RE (LOW=RX, HIGH=TX)
- **Receive mode**: default; NodeMCU is in TX mode for only ~200 µs every ~173 ms
- Null bytes (`0x00`) are dropped before entering the ring buffer; `0xFF` (bus idle) passes through

### Ring Buffer + State Machine
- `RingBuf` (16-byte circular, power-of-2 for fast modulo): stores the raw RS-485 byte stream; `ring_peek(i)` reads offset `i` back from head
- `StateMachine` (SM_IDLE → SM_DISPATCH → SM_WAIT_N → SM_PROCESS): driven byte-by-byte via `sm_process_byte()`, called from `serial_receive_byte()` in the `loop()` read path
- `cmd_payload_len()` maps command bytes to expected payload length; unknown commands return -1 (reset to idle)
- `sm_handle_frame()` is the frame handler: publishes to MQTT and checks the ring buffer directly (via `ring_peek`) to determine door source for ring events

### MQTT Topics
| Topic | Direction | Purpose |
|-------|-----------|---------|
| `intercom/ring` | publish | JSON `{"door":"building"/"garden", "addr": N}` on doorbell press |
| `intercom/open` | subscribe | holds the ATA2508 in reset and impersonates it over I2C to inject an OPEN press |
| `intercom/status` | publish | boot message (version, reset count, reset reason), open-button result, and debug |
| `intercom/history` | subscribe | dumps ring buffer contents to `intercom/status` |
| `intercom/mode` | subscribe | `"all"` = report all addresses; `"me"` = only `MY_ADDR` (0x10) |
| `intercom/reset` | subscribe | reboots the NodeMCU via `ESP.restart()` (publishes `"Rebooting..."` to `intercom/status` first) |

### Open Door Mechanism (ATA2508 I2C impersonation)
Publishing to `intercom/open` sets `s_open_req = true`. The main `loop()` checks this flag and calls `trigger_open_button()`.

The intercom MCU polls the ATA2508 capacitive touch controller over I2C at 100 kHz every ~268 ms: it writes a register address, issues a STOP, then reads one byte holding the pressed-button bitmask. Register `0x75` covers buttons 1-4, `0x76` covers buttons 5-8. The OPEN button is bit 1 (`0x02`) of `0x75`; the idle answer is `0x00`. The 7-bit address is `0x58`, i.e. `0xB0`/`0xB1` on the wire.

`trigger_open_button()` drives `PIN_TOUCH_NRST` (GPIO14 / D5) LOW so the real controller lets go of the bus, calls `i2c_serve()` to answer one `0x75` read with `0x02`, then releases NRST. The master sees the button released again on its next poll, once the real controller is back.

**The slave is bit-banged and polled, not interrupt-driven.** The ESP8266 has no I2C slave peripheral, and the Arduino core's software slave (`Wire.begin(sda, scl, addr)`) rebuilds the bus from GPIO edge interrupts. That was tried first and never matched the address once: interrupt entry plus the core's dispatcher costs ~2-4 µs against a 5 µs half-period at 100 kHz, with WiFi ISRs preempting on top, and a single missed SCL edge desyncs the bit counter. Do not go back to it.

Since we hold NRST and block for the whole open window anyway, the CPU has nothing else to do:
- `i2c_wait_start()` polls `GPI` for SDA falling while SCL is high, after first requiring an idle bus. Interrupts stay enabled — this waits up to a full poll period.
- `i2c_transaction()` then runs with interrupts **disabled** so nothing preempts it mid-byte. It reads the address, ACKs if it matches `0x58`, and either takes the register byte (write) or answers it (read).
- The ACK and the answer byte live in one function, `i2c_ack_and_send()`. **Do not split them.** They were separate at first, with the ACK helper ending in `SDA_RELEASE()` and the caller then computing the value and calling a writer; that burned ~9 µs against a ~5 µs SCL low period, so bit 7 landed after the master had sampled it and the master read `0x82` instead of `0x02`. Merged, SDA simply stays low from the ACK into bit 7 — every answer we send has bit 7 clear, so nothing has to move. Verified on a logic capture: bits are driven ~1 µs after each falling edge, and the frame decodes as a single clean `0x02`.
- Everything on the path is `IRAM_ATTR` so a flash cache miss cannot stall a byte.
- Every edge wait is bounded by `I2C_EDGE_TIMEOUT_CYCLES` (100 µs, 20x the half-period). A corrupted transaction is simply abandoned and the next poll cycle is caught instead; `OPEN_TIMEOUT_MS` (1000 ms) allows about three attempts.
- SCL is never driven, so the clock is never stretched. SDA is open-drain: the output latch is parked low by `i2c_bus_init()`, so `SDA_PULL_LOW()` only has to enable the driver and `SDA_RELEASE()` only has to disable it. No internal pull-ups — the bus is 5 V and has its own.

The master tolerates NACKs: it keeps polling on its timer the whole time the controller is held in reset, so there is no need to cover every transaction in a cycle.

### OTA Updates
`[env:nodemcuv2_ota]` in `platformio.ini` extends the USB env and swaps the upload protocol for `espota`, targeting `intercom.local:8266` with `--auth=${secrets.ota_pass}`. The new image is staged in the erased flash above the running sketch, and eboot copies it down over the app slot on the next reboot. The board's `eagle.flash.4m1m.ld` layout leaves the staging area running from the end of the sketch up to the filesystem at 0x300000 (3 MB), and the linker caps the sketch itself at ~1019 KB, so an OTA here can never run out of room. The `Updater` requires `sketch_size + image_size <= 3 MB`; layouts with a bigger filesystem (e.g. `4m3m`) shrink that to 1 MB and do impose the usual "sketch under half the slot" rule.

`ota_init()` runs from `wifi_connect()` right after `MDNS.begin(MQTT_ID)`, which is what makes `intercom.local` resolve — so `ArduinoOTA.begin(false)` is passed `false` to keep it from restarting the mDNS responder underneath us. The only loss is the `_arduino._tcp` advertisement (Arduino IDE port discovery), which nothing here uses. `begin()` is a no-op after the first call, so re-running it on every WiFi reconnect is safe.

There is no serial console (GPIO1/GPIO3 are the RS-485 bus), so OTA start/finish/error are published to `intercom/status`. `ArduinoOTA.handle()` is the first thing in `loop()`; it returns immediately when idle and blocks for the whole transfer once an update begins. The `onStart` callback clears `s_open_req` and sets `s_ota_active`, because `trigger_open_button()` blocks for up to a second with interrupts disabled — long enough to stall the transfer.

Keep the USB env as the recovery path: firmware that crashes before `ota_init()` never opens port 8266 again.

### Protocol Details
See `nade_vbus_protocol.md` for the full reverse-engineered protocol reference including frame formats, timing, address map, and hardware wiring. Key facts:
- Ring event: central substitutes `0xB0` for `0xE2` in its response byte
- Open event: monitor substitutes `0x92` for `0xE2` in its response
- Apartment address: `0x10` (apt); central A (building door): `0xFE 0x01`; central B (garden): `0xFE 0x02`
- EEPROM byte 0 stores a persistent reset counter (uint32_t)
