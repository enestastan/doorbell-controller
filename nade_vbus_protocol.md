# NA-DE V-BUS7 Intercom Protocol Reference

Reverse-engineered from a NA-DE NVM-800MC monitor (apartment `0x10`) connected to an
NA-DE V-BUS7 central unit. All data derived from logic-analyzer captures on the D1/D2
differential pair using a Kingst LA1010 at 1 MHz sample rate.

> **Note on capture tools**: The CH341 USB-UART adapter (tio, /dev/ttyUSB1) misses
> monitor response frames due to USB bulk transfer latency (1–16 ms) vs the 160 µs
> response window at 250 kbaud. All ground-truth data comes from the logic analyzer.
> The NodeMCU hardware UART + MAX485 captures 100% of frames correctly.

---

## System Architecture Overview

```
┌─────────────────────────────────────────────────────────────┐
│       NodeMCU v2 (ESP-12F)  — satellite, at monitor         │
│                                                             │
│  Hardware UART ── MAX485 ── D1/D2 bus                       │
│    • listens full byte stream continuously                   │
│    • detects ring by watching for 0xB0 response byte        │
│    • substitutes 0x92 response when open is requested       │
│                                                             │
│  D5 (GPIO14) ──[1kΩ]── copper tape ── OPEN button pad      │
│  D6 (GPIO12) ── MAX485 DE/RE direction control              │
│                                                             │
│  Built-in USB (CP2102) ── program directly, no adapter      │
│  WiFi client ── connects to ESP32-C6 AP (192.168.4.1)      │
│  MQTT publish:   intercom/ring  {"door":"building"}         │
│  MQTT subscribe: intercom/open  → substitute 0x92 + GPIO   │
└─────────────────────────────────────────────────────────────┘
                            │
                       WiFi (AP mode)
                            │
┌─────────────────────────────────────────────────────────────┐
│              ESP32-C6  (hub — anywhere in apartment)        │
│                                                             │
│  WiFi AP  ── 192.168.4.1, always up, NodeMCU connects here │
│  WiFi STA ── home router (optional, for HA / internet)      │
│  MQTT broker ── Mosquitto running locally on C6             │
│                                                             │
│  on intercom/ring → notify phone / run automations          │
│  decision to open → publish intercom/open                   │
└─────────────────────────────────────────────────────────────┘
```

**ESP32-C6** runs dual WiFi mode (AP + STA simultaneously). The intercom function runs
entirely over the ESP32-C6's own AP — independent of the home router.

---

## 1. Physical Layer (RS-485 Bus)

| Parameter | Value |
|-----------|-------|
| Bus type | RS-485 half-duplex differential pair |
| Wires | D1 (positive), D2 (negative) |
| Logic levels | 3.3 V CMOS (Vthreshold = 1.65 V) |
| Idle state | Bus HIGH (D1 high, D2 low) = 0xFF in UART stream |
| Encoding | NRZ (standard UART framing) |
| Baud rate | **250,000 baud** |
| UART format | **8N1** (8 data bits, no parity, 1 stop bit) |
| Bit period | 4 µs |
| Byte period | 40 µs (10 bits × 4 µs) |
| Direction | Half-duplex — all devices share the same pair |

### Differential decoding

```
D1=HIGH, D2=LOW  →  bus HIGH → 0xFF in idle, or data bits
D1=LOW,  D2=HIGH →  bus LOW  → start bit / data bits
```

### 0xFF = bus idle

When no device is transmitting, the RS-485 bus rests at the idle (mark) state.
In UART framing this reads as `0xFF`. Every gap between a poll and its response,
and between frames, appears as one or more `0xFF` bytes in the byte stream.

```
E1 00 0A 01 00  FF  E2 00 0A 01 02  FF  E1 00 0B 01 00 ...
               ↑                    ↑
          bus idle              bus idle
      (central releases)    (monitor releases)
```

### FF gap measurement (from captured data)

| FF count between poll and response | Frequency |
|------------------------------------|-----------|
| 0 FF bytes | ~3% (back-to-back, no gap) |
| **1 FF byte** | **~97% — overwhelmingly dominant** |
| 4 FF bytes | <1% (rare, momentary bus hesitation) |

**Conclusion**: always expect exactly 1 FF between poll end and response start.
Firmware should handle 0 or 1 FF gracefully and treat ≥1 FF as the turnaround gap.

### Note on 1 µs glitch pulses (during ring events)

RS-485 collision artifacts from multiple monitors responding simultaneously.
Not a data signal, not a second baud rate. Ignore.

---

## 2. Bus Topology

```
Central unit (master)      ─┐
Apartment monitor 0x01     ─┤
Apartment monitor 0x02     ─┤
...                         ├─── D1 / D2 ─── (single RS-485 bus)
Apartment monitor 0x0F     ─┤
Apartment monitor 0x10     ─┤   ← your apartment
                            ─┘
```

- 1 central unit (master) + 16 apartment monitors (slaves)
- **Master**: central unit — sole initiator of all polls
- **Slaves**: all apartment monitors — respond only when polled
- The physical NVM-800MC monitor **remains connected and operational**
- The NodeMCU listens passively and triggers the monitor's open button
  via capacitive injection on the ATA2508 button board

---

## 3. Device Address Map

### Active devices (confirmed responding)

| Address | Device | Response trailing byte |
|---------|--------|----------------------|
| `0x01` | Apartment monitor 1 | `0x02` |
| `0x02` | Apartment monitor 2 | `0x02` |
| … | … | `0x02` |
| `0x0F` | Apartment monitor 15 | `0x02` |
| `0x10` | **Your apartment monitor** | `0x02` |
| `0xFE 0x01` | Central unit A — building door panel | `0x05` |
| `0xFE 0x02` | Central unit B — garden door panel | `0x05` |

All 16 apartment monitors (0x01–0x10) respond at **100% rate** when present.
Central units use sub-address byte: `0xFE 0x01` = building, `0xFE 0x02` = garden.

### Unanswered poll slots (ignore — reserved/expansion hardware not installed)

The central polls these addresses every cycle but **no device ever responds**.
These slots are safely ignored in firmware.

| Poll frame | Probable purpose |
|------------|-----------------|
| `E1 00 61 00 00` | Unknown expansion slot |
| `E1 00 18 00 00` | Unknown expansion slot |
| `E1 00 00 10 00` | Unknown expansion slot |
| `E1 00 00 08 00` | Unknown expansion slot |
| `E1 00 42 30 00` | Unknown expansion slot |
| `E1 00 11 00 00` | Unknown expansion slot |
| `E1 00 40 10 00` | Unknown expansion slot |
| `E1 00 40 00 00` | Unknown expansion slot |
| `E1 00 00 00 00` | Unknown expansion slot |
| `E1 00 00 00 00` | Unknown expansion slot (duplicate) |
| `E1 00 72 02 00` | Unknown expansion slot |

Note: these frames differ from apartment polls — the command bytes at positions
3 and 4 are **not** `0x01 0x00` as in normal apartment polls. They use various
non-standard command bytes and never receive any response.

---

## 4. Bus Timing

### Poll cycle

| Parameter | Value |
|-----------|-------|
| Slot period | ~19.25 ms per slot |
| Full poll cycle | ~346 ms (18 active slots + 11 unanswered slots) |
| Slot `0x10` poll rate | ~173 ms (polled **twice** per cycle) |
| Broadcast frame period | ~1 second (inserted between cycles) |

### Poll sequence (one full cycle)

```
Active apartment slots:
  [0x01][0x02][0x03][0x04][0x05][0x06][0x07][0x08]
  [0x09][0x0A][0x0B][0x0C][0x10][0x0D][0x10][0x0E]
  [0x0F][FE·01][FE·02]

Unanswered slots (interspersed throughout cycle):
  [0x61][0x18][0x00·10][0x00·08][0x42·30][0x11]
  [0x40·10][0x40·00][0x00·00][0x00·00][0x72·02]

Broadcast (once per second):
  [01 02 03 04 05]
```

Slot `0x10` appears twice per cycle (~173 ms interval).

---

## 5. Frame Structure

Every active slot produces a **poll** from the central followed by a **response**
from the addressed device, separated by 1 FF byte of bus idle.

```
E1 00 ADDR 01 00  FF  E2 00 ADDR 01 02
└─── poll 5B ───┘     └──── response 5B ───┘
  central TX      ↑       device TX
              bus idle (1 FF byte, 40µs)
```

### Poll frame (central → device, 5 bytes, always)

```
E1  00  ADDR  01  00
↑   ↑    ↑    ↑   ↑
│   │    │    │   └── separator / end of poll
│   │    │    └────── poll command (always 0x01)
│   │    └─────────── target device address
│   └──────────────── padding (always 0x00)
└──────────────────── poll start marker (always 0xE1)
```

### Response frame — apartment monitor (device → bus, 5 bytes)

```
E2  00  ADDR  01  02
↑   ↑    ↑    ↑   ↑
│   │    │    │   └── trailing ack (0x02 = apartment idle)
│   │    │    └────── echoed command
│   │    └─────────── echoed address
│   └──────────────── padding (always 0x00)
└──────────────────── response marker (0xE2 = idle)
```

### Response frame — central unit (device → bus, 5 bytes)

```
E2  00  FE  central_addr  05
                           ↑
                    trailing ack (0x05 = central idle, not 0x02)
```

Central unit address is two-part: `0xFE` in ADDR position, sub-address
(`0x01` or `0x02`) in the command position.

### Unanswered poll (no response)

```
E1 00 61 00 00  FF  FF  FF ...  E1 00 ...
                └──────────┘
             multiple FF bytes (no response, bus stays idle)
             until central sends next poll
```

---

## 6. Response Marker Byte (B5)

The first byte of the response frame is the **response marker**. In normal idle
operation this is always `0xE2`. It changes for special events:

| Value | Meaning | Who transmits |
|-------|---------|---------------|
| `0xE2` | Idle / normal response | Any device (normal state) |
| `0x92` | **Open door command** | Monitor — substitutes for `0xE2` |
| `0xB0` | **Ring announcement** | Central — substitutes for `0xE2` in its own slot |

---

## 7. Trailing Ack Byte (B9 / last byte)

The last byte of every response frame indicates the response type:

| Value | Meaning | Context |
|-------|---------|---------|
| `0x02` | Apartment idle ack | Normal response from any apartment monitor |
| `0x05` | Central idle ack | Normal response from central unit |
| `0x00` | Open door marker | Trailing byte after open command (`0x92`) |
| `0x01` | Ring end marker | Trailing byte after ring acknowledgement |

---

## 8. All Transaction Types

### 8.1 Normal idle — apartment monitor

```
→ E1 00 <addr> 01 00     poll  (central, 5 bytes)
← E2 00 <addr> 01 02     response (monitor, 5 bytes)
```

Example — your apartment (0x10):
```
→ E1 00 10 01 00
← E2 00 10 01 02
```

### 8.2 Normal idle — central unit

```
→ E1 00 FE 01 00         poll for central A (building)
← E2 00 FE 01 05         central A response

→ E1 00 FE 02 00         poll for central B (garden)
← E2 00 FE 02 05         central B response
```

### 8.3 Broadcast / keepalive

Sent approximately once per second. No address, no response expected.

```
  01 02 03 04 05          (5 bytes, fixed, from central)
```

### 8.4 Unanswered expansion slots

```
→ E1 00 61 00 00          (no response — device not installed)
→ E1 00 18 00 00          (no response)
→ E1 00 00 10 00          (no response)
→ E1 00 00 08 00          (no response)
→ E1 00 42 30 00          (no response)
→ E1 00 11 00 00          (no response)
→ E1 00 40 10 00          (no response)
→ E1 00 40 00 00          (no response)
→ E1 00 00 00 00          (no response — appears twice)
→ E1 00 72 02 00          (no response)
```

### 8.5 Ring event (confirmed)

When a door panel button is pressed, the central uses its own poll slot to announce
the ring. The poll is the normal `E1 00 FE <central_addr> 00` but the response is
`B0 00 <my_addr> FF 00` instead of the usual `E2 00 FE <central_addr> 05`.

```
Building door rings apt 0x10:
→ E1 00 FE 01 00         poll for central A (unchanged)
← B0 00 10 FF 00         RING response (0xB0 instead of 0xE2)

Garden door rings apt 0x10:
→ E1 00 FE 02 00         poll for central B (unchanged)
← B0 00 10 FF 00         RING response (0xB0 instead of 0xE2)
```

Ring response field breakdown:
```
B0  00  10  FF  00
↑   ↑    ↑   ↑   ↑
│   │    │   │   └── end marker
│   │    │   └────── broadcast flag (0xFF)
│   │    └────────── destination apartment address (0x10)
│   └─────────────── padding
└─────────────────── ring marker (replaces 0xE2)
```

**Detection logic**: first match `E1 00 FE <central_addr> 00`, then skip all bytes
until `B0` is found, then verify the sequence is `B0 00 <my_addr> FF 00`.

### 8.6 Open door command (confirmed)

Monitor substitutes `0x92` for `0xE2` in its response. Trailing byte is `0x00`.

```
→ E1 00 10 01 00     poll (central, unchanged)
← 92 00 10 01 00     OPEN response (monitor)
```

---

## 9. Complete Frame Reference Table

| Transaction | Poll bytes | Response bytes | Notes |
|-------------|-----------|----------------|-------|
| Apt idle | `E1 00 ADDR 01 00` | `E2 00 ADDR 01 02` | All 16 apts |
| Central A idle | `E1 00 FE 01 00` | `E2 00 FE 01 05` | Building door |
| Central B idle | `E1 00 FE 02 00` | `E2 00 FE 02 05` | Garden door |
| Broadcast | `01 02 03 04 05` | none | ~1 Hz |
| Expansion slots | see §3 | none | 11 unanswered slots |
| Ring (building) | `E1 00 FE 01 00` | `B0 00 10 FF 00` | Confirmed |
| Ring (garden) | `E1 00 FE 02 00` | `B0 00 10 FF 00` | Confirmed |
| Open door | `E1 00 10 01 00` | `92 00 10 01 00` | Confirmed |

---

## 10. Event Sequence Diagrams

### 10.1 Normal idle cycle (confirmed)

```
Central                         Apartment 0x10
   │                                 │
   │─── E1 00 10 01 00 ─────────────>│
   │    [1 FF byte gap, 40µs]        │
   │<── E2 00 10 01 02 ──────────────│
   │    [~18.8 ms idle]              │
   │─── E1 00 10 01 00 ─────────────>│  (polled again — twice per cycle)
   │<── E2 00 10 01 02 ──────────────│
```

### 10.2 Ring event (confirmed)

```
Door panel   Central A/B         Bus               NodeMCU
    │             │               │                    │
    │──press──>   │               │                    │
    │             │─── E1 00 FE 01 00 ────────────────>│  normal poll
    │             │    [1 FF byte]│                    │
    │             │<── B0 00 10 FF 00 ─────────────────│  RING response
    │             │               │                    │
    │             │    [central triggers ring on monitor display]
    │             │               │                    │
    │             │─── E1 00 10 01 00 ────────────────>│  next normal poll
    │             │<── E2 00 10 01 02 ─────────────────│  idle response
```

**Firmware detection sequence**:
1. Match `E1 00 FE 01 00` or `E1 00 FE 02 00` in the byte stream
2. Skip all bytes until `B0` is found
3. Verify next 4 bytes are `00 <MY_ADDR> FF 00`
4. If match → ring confirmed, source = `central_addr` byte from step 1

### 10.3 Open door command (confirmed)

```
Central                         NodeMCU / Monitor 0x10
   │                                 │
   │─── E1 00 10 01 00 ─────────────>│  poll (5 bytes)
   │    [1 FF byte, 40µs]            │
   │<── 92 00 10 01 00 ──────────────│  OPEN response (5 bytes)
   │                                 │
   │    [door relay triggered]       │
   │                                 │
   │─── E1 00 10 01 00 ─────────────>│  next poll (normal again)
   │<── E2 00 10 01 02 ──────────────│  back to idle response
```

The central's poll is identical to a normal idle poll — it has no knowledge of
the pending open until it receives the `0x92` response marker. The relay is
triggered by the central upon receiving `0x92`. Bus resumes normal polling
immediately on the next cycle.

---

## 11. MAX485 Direction Control (DE / /RE)

```
Idle / receive mode:
  DE  = LOW   → driver disabled (NodeMCU never drives bus)
  /RE = LOW   → receiver enabled (always listening)
  GPIO12 = LOW  (DE and /RE tied together)

Transmit mode (during H2 response window only):
  DE  = HIGH  → driver enabled
  /RE = HIGH  → receiver disabled
  GPIO12 = HIGH

Timing:
  1. GPIO12 = HIGH
  2. delayMicroseconds(4)     ← 1 bit period settling
  3. Serial.write(data, len)
  4. Serial.flush()           ← wait until last bit sent
  5. delayMicroseconds(4)
  6. GPIO12 = LOW             ← back to receive
```

The NodeMCU is in receive mode >99.9% of the time. The transmit window is only
~200 µs every ~173 ms (your apartment's poll slot).

---

## 12. UART Configuration

| Parameter | Value |
|-----------|-------|
| Baud rate | 250,000 |
| Data bits | 8 |
| Parity | None |
| Stop bits | 1 |
| Bit period | 4 µs |
| Byte period | 40 µs |

250 kbaud on ESP8266: `Serial.begin(250000)` — exact clock division, 0% error.

---

## 13. Hardware Design — NodeMCU v2 (ESP-12F)

### 13.1 NodeMCU v2 pin mapping

| NodeMCU label | GPIO | Function |
|---------------|------|----------|
| RX | GPIO3 | **MAX485 RO → RX** (via 10kΩ/20kΩ divider) |
| TX | GPIO1 | **MAX485 DI ← TX** |
| D5 | GPIO14 | **Copper tape OPEN button injection** |
| D6 | GPIO12 | **MAX485 DE + /RE** (LOW=RX, HIGH=TX) |
| D3 | GPIO0 | Boot mode — leave with pull-up, do not use |
| D4 | GPIO2 | Boot mode — leave with pull-up, do not use |
| D8 | GPIO15 | Boot mode — leave with pull-down, do not use |
| VIN | — | 5V input from LM2596 |
| GND | — | Ground |

### 13.2 Power supply chain

```
24V DC (intercom bus)
    │
    ├──[100µF]── GND          ← input bulk cap
    │
[LM2596 module — set to 5.0V before connecting]
    │
    ├──[100µF]── GND          ← output bulk cap
    ├── MAX485 VCC (5V)
    └── NodeMCU VIN           → onboard AMS1117 → 3.3V for ESP-12F

⚠ Do NOT connect 24V directly to NodeMCU VIN
```

### 13.3 MAX485 wiring

```
Bus D1 ──[100Ω]── MAX485 A
Bus D2 ──[100Ω]── MAX485 B
                  MAX485 VCC ── 5V
                  MAX485 GND ── GND
                  MAX485 RO ──[10kΩ]──┬── NodeMCU RX (GPIO3)
                                     [20kΩ]
                                      │
                                     GND
                  MAX485 DI ──────── NodeMCU TX  (GPIO1)
                  MAX485 DE ──────── NodeMCU D6  (GPIO12)
                  MAX485 /RE ─────── NodeMCU D6  (GPIO12)  ← tie to DE

NodeMCU D5 (GPIO14) ──[1kΩ]── copper tape on OPEN button electrode
```

### 13.4 Component list

| Component | Part | Qty | Notes |
|-----------|------|-----|-------|
| MCU | NodeMCU v2 (ESP-12F) | 1 | Built-in CP2102, AMS1117, breadboard pins |
| RS-485 transceiver | MAX485 | 1 | 5V device |
| Buck converter | LM2596 module | 1 | 24V → 5V |
| Bus protection | 100Ω resistor | 2 | Series on D1 and D2 |
| Level shift upper | 10kΩ resistor | 1 | MAX485 RO → RX divider |
| Level shift lower | 20kΩ resistor | 1 | MAX485 RO → RX divider |
| Touch injection | 1kΩ resistor | 1 | GPIO14 → copper tape |
| Input bulk cap | 100µF electrolytic | 1 | LM2596 input |
| Output bulk cap | 100µF electrolytic | 1 | LM2596 output |
| Open button | Copper tape ~1 cm² | 1 | Over OPEN button electrode |

### 13.5 Capacitive touch injection

Button board: **ATA2508** capacitive touch controller, I2C, 5-pin (5V SDA SCL NRST GND),
6 touch pads, no interrupt line.

```
NodeMCU D5 (GPIO14) ──[1kΩ]── copper tape (~1 cm²) over OPEN button electrode
```

Pulse GPIO14 HIGH for 80–150 ms to simulate a finger press.
Test: touch a 3.3V wire to the OPEN electrode while monitor is powered — if it
responds, capacitive injection will work.

---

## 14. Arduino IDE Setup

```
Board Manager URL:
  http://arduino.esp8266.com/stable/package_esp8266com_index.json

Board:
  Tools → Board → ESP8266 Boards → NodeMCU 1.0 (ESP-12E Module)

Settings:
  Flash Size:    4MB (FS: 2MB OTA: ~1019KB)
  Upload Speed:  115200
  CPU Frequency: 80MHz

Libraries:
  PubSubClient  by Nick O'Leary  (MQTT client)
```

---

## 15. Key Findings Summary

| Finding | Detail |
|---------|--------|
| Protocol | Proprietary RS-485 UART, 250 kbaud 8N1 |
| Bus master | Central — sole poll initiator |
| Poll frame | 5 bytes: `E1 00 ADDR 01 00` |
| Apt response | 5 bytes: `E2 00 ADDR 01 02` |
| Central response | 5 bytes: `E2 00 FE [01\|02] 05` |
| FF between frames | 0 or 1 byte (1 FF = ~97% of cases) |
| 0xFF meaning | Bus idle — UART mark state, no driver active |
| Unanswered slots | 11 expansion slots, always ignored, no response ever |
| All 16 apts respond | 100% response rate confirmed by logic analyzer |
| CH341 unreliable | Misses 160µs responses due to USB latency — use LA for analysis |
| Ring mechanism | Central substitutes `0xB0` for `0xE2` in its own slot — confirmed |
| Ring detection | Match `E1 00 FE xx 00`, skip to `B0`, verify `00 MY_ADDR FF 00` |
| Open mechanism | Monitor substitutes `0x92` for `0xE2`, trailing `0x00` — confirmed |
| Central A | `0xFE 0x01` — building door, trailing ack `0x05` |
| Central B | `0xFE 0x02` — garden door, trailing ack `0x05` |
| Your apartment | `0x10`, polled twice per cycle (~173 ms) |
| Button board | ATA2508 capacitive, 6 buttons, I2C (5V SDA SCL NRST GND) |
| Open button injection | Copper tape + 1kΩ on D5 (GPIO14), 80–150 ms pulse |
| RS-485 transceiver | MAX485 (5V) — 10kΩ/20kΩ divider on RO→RX |
| Power | 24V → LM2596 (5V) → NodeMCU VIN → onboard AMS1117 (3.3V) |

---

## 16. Implementation Checklist for Claude Code

### NodeMCU firmware
- [ ] Board: `NodeMCU 1.0 (ESP-12E Module)` in Arduino IDE
- [ ] `Serial.begin(250000)` — 0% baud error on ESP8266
- [ ] GPIO12 = LOW at startup (DE/RE = receive mode)
- [ ] GPIO14 = LOW at startup (touch injection off)
- [ ] Sliding 10-byte ring buffer — process every byte as it arrives
- [ ] 0xFF bytes pushed into buffer but otherwise transparent
- [ ] Poll detection: `E1 00 MY_ADDR 01 00` in tail of buffer
- [ ] Ring detection: match `E1 00 FE xx 00`, skip bytes until `B0`, verify `00 MY_ADDR FF 00`
- [ ] Ring source: `central_addr` from matched poll (`0x01`=building, `0x02`=garden)
- [ ] Normal response: `E2 00 MY_ADDR 01 02` (5 bytes)
- [ ] Open response: `92 00 MY_ADDR 01 00` (5 bytes)
- [ ] DE HIGH before TX, `Serial.flush()`, DE LOW after
- [ ] MQTT reconnect in `loop()` for WiFi and broker drops
- [ ] Copper tape: GPIO14 HIGH 100 ms then LOW
- [ ] Publish `intercom/ring` with JSON door source
- [ ] Subscribe `intercom/open` → `open_requested = true`
- [ ] Ignore unanswered expansion slot polls (no action needed)

### ESP32-C6 hub
- [ ] `WIFI_MODE_APSTA` — dual WiFi AP + STA
- [ ] AP SSID/password matches NodeMCU config
- [ ] Mosquitto MQTT on `192.168.4.1:1883`
- [ ] Subscribe `intercom/ring` → notifications / automations
- [ ] Publish `intercom/open` → triggers NodeMCU

### Hardware
- [ ] LM2596 set to **5.0V** before connecting any load
- [ ] 100µF cap on LM2596 input and output
- [ ] LM2596 5V → NodeMCU **VIN** (not 3V3 pin directly)
- [ ] MAX485 VCC from 5V rail
- [ ] 10kΩ/20kΩ divider on MAX485 RO → NodeMCU RX
- [ ] 100Ω series resistors on D1 and D2
- [ ] 1kΩ between GPIO14 and copper tape
- [ ] Copper tape (~1 cm²) firmly over OPEN button electrode
- [ ] Test capacitive injection before final assembly
- [ ] Do NOT connect 24V to NodeMCU VIN directly
