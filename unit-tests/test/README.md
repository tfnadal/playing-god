# Tests for `lib/gizmo_logic` – brief for the test-writing AI

The code in `lib/gizmo_logic` was written by one AI; **you write the tests**, without changing the code. If a test
shows a bug, leave the test failing and note it at the top of the test file – don't "fix" the test to pass.

- Framework: Unity, via PlatformIO. Run from `code/unit-tests`: `pio test -e native`.
- One folder per module: `test/test_protocol/`, `test/test_panel/`, `test/test_umbrella/`, each with a `.cpp`
  containing `setUp`, `tearDown`, the tests and a `main()` that calls `UNITY_BEGIN()` / `RUN_TEST` / `UNITY_END()`.
- The headers (`protocol.h`, `panel_logic.h`, `umbrella_logic.h`) document the intended behaviour. Test against them
  and against the project brief (`PROJECT_BRIEF.md` one folder up from `code/`).
- Times are `uint32_t` ms. **Always include millis() wrap-around cases** (e.g. start at `0xFFFFFF00`).

## What to cover (edge and error cases especially)

### protocol
- `parsePanel` / `formatPanel`: round trip of every zone and sun 0/100; trailing `\r\n` and spaces accepted;
  rejected: missing/extra/reordered fields, double spaces, signs (`-5`, `+5`), out-of-range (sun 101, zone 0/9,
  wind 2), very long numbers, trailing junk, empty string, NULL pointers, truncated packets; `*out` must be
  **unchanged** after any rejection; `formatPanel` with out-of-range values or a too-small buffer returns 0.
- `parseUmbrellaMsg`: both messages, with/without trailing newline; near-misses (`WIND`, `WIND RETURNS`, lowercase).
- `parseBela` / `formatBela`: all four commands; `SUN5`, `SUNNY 5`, `RAIN 0`, `RAIN 9`, `WIND 3`, lowercase.
- `linkLost`: exactly at the timeout (not lost), 1 ms over (lost), across the wrap.

### panel
- `sunPercent`: below/at ambient, at/above max, midpoints, `maxRaw <= ambient`.
- `sunActive`: hysteresis both ways, exactly on each threshold.
- `zoneFromSteps`: every 45° boundary, negative steps, many turns both ways, large values, `stepsPerTurn` 0 or negative.
- `BlowDetector`: exactly `holdMs` counts, 1 ms short doesn't; a dip below the threshold restarts the timer;
  one long blow = one event; needs a quiet gap before the next; level exactly at the threshold; wrap.
- `Candle`: full cycle; blow while OUT/RELIGHTING ignored; RETURN while LIT ignored; DONE while OUT → LIT;
  repeated DONE/RETURN; both timeouts (exact and +1 ms); `candleWindOn` in each state; brightness at 0, mid, end of
  the fade and after it; `fadeMs = 0`; wrap.

- Blow vs bump: `highPassInit`/`highPassStep` (DC in -> decays to ~0; a 1 kHz sine at 8 kHz passes nearly
  unchanged; cutoff 0 = pass-through); `steadiness` (equal values = 1, one spike among zeros ~0, all zero = 1,
  n = 0, NULL); `blowLevel` exactly at `minSteady`; `sustainedPeak` (a single spike doesn't win over a lower held
  run, span > n, span 0, n 0, NULL, negative values).

### umbrella
- `weatherMode`: all combinations, zone 1 = rain off, zones out of range.
- `panelAnim`: every weather × panels 0–5, plus panel −1 and 6.
- `rainFlashRate` / `rainFlashChance`: the zone table from the brief, symmetric (2=8, 3=7, 4=6), bad zones, frameMs ≤ 0, cap at 1.
- `risingEdge`: repeated true gives one edge; false→true→false→true gives two.
- `WindSeq`: full sequence and the event at each step; trigger while running ignored; hold time exact; abort
  from each step; wrap during HOLD.
- `stalled`: inside the grace period, exactly at stallMs, wrap.
- `sFromAlpha` / `alphaFromS`: the table in brief section 4.2 (within ~0.05 mm / 0.1°), round trips, clamping
  beyond the ends; `sToCounts` / `countsToS` at 0, open, full stroke, `strokeCounts = 0`.
- Colours: `rgbScale`/`rgbLerp` clamp k/t outside 0–1; `limitWhite` on full white and near-white (smallest channel
  must end ≤ maxWhite) and leaves saturated colours untouched; `sunColour` at 0, `SUN_RED_FROM`, 1 and outside 0–1;
  `rainbowColour` ends are red/pink, n = 0/1/2, i out of range; `currentLimitScale` under/over budget, budget 0,
  n = 0, NULL.
- `pulseWave`: 0 at phase 0, 1 at half a period, back to 0 at a full period; phase shifts it; `periodMs = 0`;
  huge `now` values and the wrap (must stay within 0–1).
- `lightningLevel`: 0 in the gaps, the flash levels inside them, the afterglow fading to 0, exactly 0 from
  `LIGHTNING_MS` on, and never above 1. **Check the brief's rule: after `limitWhite(c, 102)`, no colour is ever (255,255,255), whatever goes in.**
