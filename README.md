# Gizmo – "Playing God" umbrella: code

Project brief: `../PROJECT_BRIEF.md` (read it first). Every folder with a `platformio.ini` is its own PlatformIO
project: open that folder in VS Code, or `cd` into it and run `pio run -t upload`, then `pio device monitor`.

```
code/
  lib/gizmo_logic/   shared pure logic used by both ESPs (messages, sun/rain/wind, motor maths, LED colours)
  lib/gizmo_link/    ESP-NOW link used by both ESPs (broadcast, fixed channel 1)
  unit-tests/        PC tests for lib/gizmo_logic:  pio test -e native
  hardware-tests/    small test programs, one per part of the hardware
  docs/              mechanism notes and an old schematic
  umbrella/          FINAL program for the umbrella board (LEDs + motor + panel link) - COM5
  panel/             FINAL program for the control panel (inputs -> ESP-NOW) - COM10
  (coming later: bela/)
```

## umbrella/

LEDs + motor, driven by the panel over ESP-NOW. Typing a weather command switches to LOCAL mode (panel ignored)
until `panel`. Panel silent for 3 s = idle. `?` lists the commands:

- Weather: `s` / `s 45` sun, `r 3` rain zone, `b` rainbow, `w` wind (lightning + flip), `light` lightning only, `0` all off.
- Motor: hold UP/DOWN arrow to jog; `h` home (runs up until the encoder stops = folded, 0); `o` = open here (saved);
  `go f` / `go o` / `go u` (inside-out = runs down until the encoder stops); `z` = folded here by hand; `x` stop.
  First time: `h`, jog to open, `o`. Every run = jog power (60 %) with a 300 ms soft start; ends found by the encoder.
- LEDs: `show sun|rain|rainbow|off|auto` (one animation on every connected panel), `t` colour test on/off (all strands cycle R/G/B),
  `i` identify on/off (panel n = n green seeds, base = 7), `m 0-255` brightness. `p` status.

Sound: every line sent to the Bela (UART GPIO43 TX, 115200) is echoed on USB as `BELA ...`; `thunder` sends WIND only.

Files: `src/main.cpp` (commands, wind sequence, idle fold), `src/sound.cpp` (Bela UART lines), `src/leds.cpp` (animations + tests; all 6 panels connected in
`PANEL_CONNECTED`), `src/motor.cpp` (jog-style runs, ends found when the encoder stops, saved open position; position saved at every stop).

## panel/

Inputs -> `P sun=.. zone=.. wind=..` sent over ESP-NOW on every change and once a second (changes also printed).
Sun = % brighter than the room (ambient measured at boot, `c` to redo). Rain = knob angle, zones 1-8, wrapping
every turn (20 clicks). Wind = blow held at 50 % of the `t` calibration for 0.5 s: candle out until the umbrella
says `WIND RETURN` (fade up) / `WIND DONE` (lit) - type those to test, timeouts relight it anyway.
Commands (+ Enter): `p` status, `c` ambient, `t` mic calibration, `s 45`/`s` and `r 5`/`r` overrides, `w` fake blow,
`d` `m` `x` `l` debug.

## hardware-tests/

| Folder | Board | What it does |
|---|---|---|
| `encoder-turns/` | Umbrella (Thing Plus S3) | Phase 0: encoder counts per screw turn (`z`, `t N`, `mm X`, `go N`, `f` FAULT check) |
| `motor-jog-100/` | Umbrella (Thing Plus S3) | Hold arrows to run at 100 % (or `pwm 70`), no safety logic; prints speed, current, FAULT - finds mechanical binding |
| `motor-and-leds/` | Umbrella (Thing Plus S3) | Motor + 7 LED strands together: arrows / 0-100 / `rain` / `sun` / `test` / `id` / `demo` |
| `control-panel/` | Panel (XIAO S3) | Mic = WIND, encoder = RAIN, TEMT6000 = SUN, candle LED; `t` mic calibration |
| `mic/` | Panel (XIAO S3) | Mic check: 3 s quiet + 30 s recording, level graph and verdict |
| `leds-7-strands/` | Old SparkFun ESP32 | 7 strands, rain / sun patterns, current-limited |
| `leds-single-strand/` | Old SparkFun ESP32 | First single-strand rain / sun test with a colour-order check |
| `motor-simple/` | Old SparkFun ESP32 | PWM + encoder count, 0-100 % position |
| `motor-jog/` | Old SparkFun ESP32 | Arrow-key jog for stall diagnosis (current / rpm) |
| `motor-full/` | Old SparkFun ESP32 | Older full motor firmware: homing, soft limits, moves (see `docs/mechanism-brief.md`) |

## docs/

| File | What |
|---|---|
| `mechanism-brief.md` | Linkage geometry and limits. Out of date on the motor (says FIT0521 1:34) and lead ("2 mm" is the pitch; lead is 8 mm) |
| `umbrella-motor-led-schematic.*` | Older motor + LED schematic |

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

