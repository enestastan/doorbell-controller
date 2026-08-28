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
```

`WIFI_SSID`/`WIFI_PASS` are the home WiFi credentials. `MQTT_HOST` is either a literal broker IP or any non-IP value (e.g. `mydevice.local`) to trigger mDNS `_mqtt._tcp` discovery. The build will fail with a `#error` if any of the three defines are missing.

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

The intercom MCU polls the ATA2508 capacitive touch controller (7-bit address `0x58`) over I2C at 100 kHz: it writes a register address, issues a STOP, then reads one byte holding the pressed-button bitmask. Register `0x75` covers buttons 1-4, `0x76` covers buttons 5-8. The OPEN button is bit 1 (`0x02`) of register `0x75`; the idle answer is `0x00`.

`trigger_open_button()` drives `PIN_TOUCH_NRST` (GPIO14 / D5) LOW so the real controller lets go of the bus, enables the slave on `0x58`, answers a single `0x75` read with `0x02`, then parks the address and releases NRST. It publishes the result to `intercom/status`.

Slave implementation notes:
- Uses the ESP8266 Arduino core's built-in I2C slave (`Wire.begin(sda, scl, address)` + `onReceive`/`onRequest`) on `PIN_I2C_SDA` (GPIO4 / D2) and `PIN_I2C_SCL` (GPIO5 / D1). It is bit-banged on GPIO edge interrupts; the core clock-stretches SCL while the `onRequest` callback runs in the SDK event task, so that callback must stay short (no logging, no MQTT).
- `i2c_slave_init()` runs once at boot and leaves the slave parked: address set to the reserved `0x7F` and both pin interrupts masked. The core's slave ISRs are attached once and cannot be re-attached after `detachInterrupt()`, so `i2c_irq_enable()` masks/unmasks the pin's edge interrupt directly in `GPC(pin)`. The NodeMCU is therefore off the bus, and off the CPU, except during an open.

### Protocol Details
See `nade_vbus_protocol.md` for the full reverse-engineered protocol reference including frame formats, timing, address map, and hardware wiring. Key facts:
- Ring event: central substitutes `0xB0` for `0xE2` in its response byte
- Open event: monitor substitutes `0x92` for `0xE2` in its response
- Apartment address: `0x10` (apt); central A (building door): `0xFE 0x01`; central B (garden): `0xFE 0x02`
- EEPROM byte 0 stores a persistent reset counter (uint32_t)
