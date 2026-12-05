# Umbrella mechanism – brief for firmware (ESP32-S3 motor control)

This file describes how the "Playing God" umbrella mechanism moves, so motor-control code can respect its limits. All dimensions are in mm and angles in degrees. Values come from the CAD model and the linkage maths; items marked **VERIFY** must be checked on the real hardware.

## 1. What moves

- A **FIT0521** gearmotor (6 V rated, run at 5 V, 1:34 gearbox, Hall quadrature encoder) is coupled to a vertical **T8 lead screw, 2 mm lead (single start)**.
- A T8 flange nut rides on the screw. The nut is fixed to a 3D-printed **nut adapter** that cannot rotate, so screw rotation makes the nut travel up and down.
- **Six identical ribs** hang off the adapter. Each rib has:
  - a short **root link** joining the nut adapter to the crank pin of segment 1;
  - **segment 1**, pivoting on the fixed frame fin;
  - **segments 2 and 3**, hinged in series and driven by two **slotted links**.
- Moving the nut **down** rotates every rib **up**, from folded → open → inside-out. Moving it **up** folds the ribs down. All six ribs always move together.
- The slotted links are **slack while folding**: segments 2 and 3 simply hang. They pull tight only past "open", where they bend the outer segments further up for the inside-out shape.
- The 2 mm-lead screw is **self-locking**. The umbrella cannot back-drive the motor, so it holds position with the driver asleep and the motor unpowered.

## 2. Coordinates used in this brief

- **`s` = nut travel in mm, measured downward from the fully-folded position.** `s = 0` is fully folded; `s` increases as the umbrella opens.
- **`α` = rib angle** (segment 1 rotation). Negative means pointing down (folded), 0 means horizontal (open), positive means tipped up (inside-out).
- **Motor turns** means turns of the screw (the gearbox output). The motor shaft turns 34× more.

## 3. Hard limits

| State | `s` (mm) | Screw turns from folded | Rib angle `α` |
|---|---|---|---|
| **Fully folded (upper end stop)** | **0.00** | 0.00 | −78° |
| **Open (ribs horizontal)** | **22.28** | 11.14 | 0° |
| **Fully inside-out (lower end stop)** | **34.24** | 17.12 | +42° |

- **Total stroke: 34.24 mm = 17.12 screw turns.**
- Beyond these limits the linkage jams. Past the fold limit the root link goes over-centre; past inside-out the crank runs out of travel. **Never command past them.**
- **Soft limits for firmware:** use `s_min = 0.5` and `s_max = 33.7` (0.5 mm inside each end) unless a homing routine has measured the true ends.

## 4. Nut travel ↔ rib angle

The relationship is non-linear, so interpolate this table, or use the formula below it.

| `s` (mm) | Screw turns | `α` (°) |
|---|---|---|
| 0.00 | 0.00 | −78.0 |
| 2.50 | 1.25 | −69.5 |
| 5.00 | 2.50 | −60.4 |
| 7.50 | 3.75 | −50.9 |
| 10.00 | 5.00 | −41.6 |
| 12.50 | 6.25 | −32.5 |
| 15.00 | 7.50 | −23.7 |
| 17.50 | 8.75 | −15.3 |
| 20.00 | 10.00 | −7.2 |
| 22.28 | 11.14 | 0.0 |
| 25.00 | 12.50 | +8.6 |
| 27.50 | 13.75 | +16.6 |
| 30.00 | 15.00 | +25.0 |
| 32.50 | 16.25 | +34.3 |
| 34.24 | 17.12 | +42.0 |

Forward formula (angle → nut height), all dimensions in mm. The pivot is at (48.2, 0), the crank radius is 18.2, the root-link pin is at x = 31.4, and the root link is 21 long:

```
cx = 48.2 - 18.2*cos(α)
cy = -18.2*sin(α)
y_pin(α) = cy - sqrt(21² - (cx - 31.4)²)      // nut pin height
s(α) = y_pin(-78°) - y_pin(α)                // y_pin(-78°) = 1.322
```

Invert it by bisection, or use the table.

## 5. Encoder and position

- The encoder is quadrature on GPIO 1 (A) and GPIO 2 (B); count both edges of both channels (×4).
- **Counts per screw turn ≈ 4 × 11 × 34 = 1496 (VERIFY).** DFRobot's page also quotes 341.2, which is inconsistent. Measure it by running exactly 10 screw turns and reading the count.
- **Counts per mm of nut travel = counts_per_turn / 2** (≈ 748 if the figure above holds).
- The encoder is incremental, so **position is lost at power-off**. The firmware must home on boot (section 7) or store the last position in flash; homing is safer.
- **Direction (VERIFY):** which motor direction (PH high or low) moves the nut down depends on the wiring. Calibrate once and store a sign constant. Also check that the encoder count rises as `s` increases; if not, swap A/B in software.

## 6. Motor, driver and electrical limits

| Item | Value |
|---|---|
| Driver | Pololu DRV8874 carrier, PH/EN mode (PMODE tied to GND) |
| Pins | EN/PWM = GPIO 5 (20 kHz, 10-bit), PH/dir = GPIO 6, SLEEP = GPIO 7 (high = on), FAULT = GPIO 4 (low = fault, use the internal pull-up), CS = GPIO 10 |
| Current sense | CS ≈ 1.1 V/A, read through a ÷2 divider: `amps = mV_at_GPIO10 × 2 / 1100` |
| Hardware current limit | ≈ 0.63 A (2.7 kΩ from VREF to GND, SLEEP at 3.3 V) |
| Whole-project supply | 2 A total at 5 V, shared with the Bela, LEDs, amp and haptics |
| Expected running current | ≈ 0.2–0.25 A (gravity load ≈ 30 N on the nut with 6 × 20 g ribs + 120 g fabric) |
| Stall threshold | Treat current ≥ 0.55 A for > 300 ms, or no encoder movement for > 300 ms while driving, as a stall → stop |
| Speed | ≈ 165 screw rpm at full PWM → ≈ 5.5 mm/s → full stroke ≈ 6 s |
| Stopping | EN low = brake. SLEEP low = coast and lowest power; this is safe because the screw self-locks |
| Power budget | While the motor runs, other loads (LEDs, audio) should be reduced, e.g. LED brightness capped |

## 7. Required behaviours

1. **Homing on boot:**
   - Drive slowly (≈ 30 % PWM) toward folded (nut up) until a stall is detected (current at the limit or no encoder movement).
   - Back off 0.5 mm and set `s = 0.5`.
   - Optionally also home to the inside-out stop once and record the measured stroke.
   - Never home at full speed.
2. **Soft limits:**
   - Clamp every target to `[s_min, s_max]`.
   - Decelerate over the last ~2 mm before either limit.
3. **Moves:**
   - Position control on `s`, with a trapezoidal speed profile (ramp up/down over ~0.5 s).
   - A small deadband (±0.1 mm) at the target, then brake and sleep the driver.
4. **Named states:**
   - `FOLDED` (`s` ≈ 0.5)
   - `OPEN` (`s` = 22.28)
   - `INSIDE_OUT` (`s` ≈ 33.7)
   - Any intermediate `α` via the table, e.g. for the "wind" effect, which flips faster or slower with wind intensity.
5. **Fault handling:**
   - On FAULT low, or on a stall away from an end stop: stop, sleep the driver, flag an error, and refuse further moves until re-homed.
6. **Never** drive with SLEEP high and no position known, except during homing.

## 8. Other context

- **Hardware:** the board is a SparkFun ESP32-S3 Thing Plus. Pin labels on the board are the GPIO numbers. GPIO 16 drives the 50 NeoPixel seeds; avoid GPIO 0, 45 and 46 (onboard functions).
- **Control input:** the control panel's ESP32 sends rain / sun / wind values; the umbrella ESP32 maps wind intensity to rib movement. The Bela Gem handles audio and haptics.
- **Motor firmware:** `code/esp32-motor-test/src/main.cpp` (PlatformIO). Implements sections 5-7; calibration constants marked VERIFY are at the top of the file.
- **Wiring:** `code/esp32-motor-test/umbrella-motor-led-schematic.png`.
