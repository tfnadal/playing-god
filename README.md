# Gizmo – "Playing God" umbrella

ESP32-S3 firmware for the umbrella mechanism and LED seeds. Each folder is its own PlatformIO project
(`pio run -t upload`, then `pio device monitor`).

| Folder | What |
|---|---|
| `src/`, `platformio.ini` | NeoPixel seeds – RAIN / SUN animations |
| `esp32-motor-test/` | Full motor firmware: homing, soft limits, position moves, wind (see `mechanism-brief.md`) |
| `esp32-motor-jog/` | Minimal stall-diagnosis jog: hold DOWN/UP arrow to run, `+`/`-` to change the stall limit |
| `mechanism-brief.md` | Mechanism geometry, limits and required firmware behaviour |
