# bela/

Bela Gem Stereo (PocketBeagle 2) side of the Gizmo umbrella.

## UART from the umbrella ESP (one-time setup)

Wiring: ESP GPIO43 (TX) -> P2.20, ESP GPIO44 (RX) <- P1.20, shared GND. Both 3.3 V.

`PB2-UART4.dtso` enables UART4 on those pins as `/dev/ttyS4` (values from the Bela knowledge base,
"Device tree overlays", Bela Gem / PocketBeagle 2 section). On the Bela, as root:

1. `cp /boot/firmware/extlinux/extlinux.conf /boot/firmware/extlinux/extlinux.conf.bak` (backup!)
2. Put the file in `/opt/source/dtb-<version>/src/arm64/overlays/`, then in `/opt/source/dtb-<version>/`
   run `make` and `./build_n_install.sh` (installs `PB2-UART4.dtbo` to `/boot/firmware/overlays/`).
3. In `/boot/firmware/extlinux/extlinux.conf`, block `label microSD (default)`: add ` /overlays/PB2-UART4.dtbo`
   to the END of its `fdtoverlays` line (keep the overlays already there). Reboot.
4. Check: `ls /proc/device-tree/chosen/overlays/` lists PB2-UART4, and `ls /dev/ttyS4` exists.
5. Test with the umbrella: `stty -F /dev/ttyS4 115200 raw -echo && cat /dev/ttyS4` - the umbrella's
   `BELA ...` lines (e.g. type `thunder` on the umbrella) should appear.

If the board won't boot or no Bela program runs: one overlay failed, so none loaded. Restore the `.bak`
(also possible from the SD card on a computer: `extlinux/extlinux.conf` on the boot partition).

## The Bela program (`gizmo/`)

`gizmo/render.cpp` reads the umbrella's lines from `/dev/ttyS4` (in an auxiliary task, not in `render()`) and mixes:
sun loop (volume = SUN %), the zone's rain loop (crossfaded on zone changes; 2/8 -> 30, 3/7 -> 60, 4/6 -> 90,
5 -> 120, 1 = off) with the umbrella-rain bed (`rain_umbrella.wav`) layered under it whenever it rains (louder
towards zone 5), thunder one-shot on WIND, everything faded out on STOP. Repeats change nothing. Each .wav is
resampled to the Gem's rate on the fly, so any sample rate works. Levels: `MASTER_GAIN`, `SUN_GAIN`, `RAIN_GAIN`,
`WIND_GAIN`, `RAIN_BED_GAIN` and the per-zone `BED_LEVEL` table at the top.

Install: in the Bela IDE make a new C++ project `gizmo` and put these in its folder:
`render.cpp`, `protocol.h`, `protocol.cpp` (from `code/bela/gizmo/`) and the sounds `sun.wav`, `30.wav`, `60.wav`,
`90.wav`, `120.wav`, `rain_umbrella.wav`, `thunder_wind.wav` (from `Gizmo/sounds/wav/`, credits in `sounds/CREDITS.md`). Drag-and-drop into the IDE file list, or from a
terminal on the PC: `scp render.cpp protocol.* ../../../sounds/wav/*.wav root@bela.local:Bela/projects/gizmo/`.
Run it: the console lists each loaded file and then `RX ...` for every line from the umbrella.
Missing sounds only print a warning. To start on boot: IDE project settings -> Run on boot.

