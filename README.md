# Gizmo – "Playing God" umbrella

ESP32-S3 firmware for the umbrella mechanism and LED seeds. Each folder is its own PlatformIO project
(`pio run -t upload`, then `pio device monitor`).

| Folder | What |
|---|---|
| `src/`, `platformio.ini` | NeoPixel seeds – RAIN / SUN animations |
| `esp32-motor-test/` | Full motor firmware: homing, soft limits, position moves, wind (see `mechanism-brief.md`) |
| `esp32-control-panel-test/` | **Control panel XIAO ESP32-S3: MAX9814 mic (D0) = WIND, rotary encoder (D2/D4) = RAIN %, TEMT6000 (D1) = SUN on/off + %** |
| `esp32-mic-test/` | **Mic check (XIAO, MAX4466 on D0): 3 s quiet + 30 s recording, prints each 100 ms as a 0-100 % level + graph + verdict** |
| `esp32-gizmo-test/` | **Motor + 7 LED strands together (perfboard v2) – arrows / 0-100 / rain / sun / demo** |
| `esp32-leds-7/` | **7 LED strands (GPIO 16, 14, 15, 17, 18, 42, 21) – RAIN / SUN, current-limited** |
| `esp32-motor-simple/` | **Simple control: PWM + encoder count, 0-100 % linear position, no current logic** |
| `lib/gizmo_logic/` | **Shared pure logic for both ESPs: message formats, sun/rain/wind/candle, weather, wind sequence, linkage maths, LED colours** |
| `logic-tests/` | **PC unit tests for `lib/gizmo_logic`: `pio test -e native` (tests written by a separate AI, see `test/README.md`)** |
| `phase0-encoder-turns/` | **Phase 0: measure encoder counts per output turn (tape flag + `z`, `t 10`, `mm X`, `go N`)** |
| `esp32-motor-jog/` | Minimal stall-diagnosis jog: hold DOWN/UP arrow to run, prints current / rpm / HW-LIMIT |
| `mechanism-brief.md` | Mechanism geometry, limits and required firmware behaviour |

## Messages (defined once in `lib/gizmo_logic/protocol.h`)

All plain text, so they can be typed by hand in a serial monitor. Parsers reject anything malformed or out of range.

### Panel → umbrella (ESP-NOW)

| Message | Fields | When |
|---|---|---|
| `P sun=45 zone=3 wind=1` | sun 0–100 %, zone 1–8 (1 = rain off), wind 0/1 | On every change + once a second (heartbeat). Always the whole state |

`wind=1` from the candle being blown out until `WIND DONE` (or the panel's timeout). The umbrella acts on wind 0 → 1.

### Umbrella → panel (ESP-NOW)

| Message | Meaning |
|---|---|
| `WIND RETURN` | Ribs start going back to open → candle starts relighting |
| `WIND DONE` | Ribs back at open → candle fully lit, wind = 0 |

### Umbrella → Bela (UART, ESP GPIO43 TX / 44 RX, 115200, one message per line)

| Message | Meaning |
|---|---|
| `SUN 45` | Sun sound volume 0–100 % |
| `RAIN 3` | Rain zone 1–8 (1 = off; 2/8 → `30.wav`, 3/7 → `60.wav`, 4/6 → `90.wav`, 5 → `120.wav`) |
| `WIND` | Thunder one-shot, layered on top |
| `STOP` | Silence everything (idle, folded, or panel lost) |

