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
