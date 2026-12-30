# Bitstream

Builds the FPGA configuration for the board (`rtl/gpu_chip.v`) with open tools only.

| File | Description |
|------|------------|
| build.sh | Entire build: synthesis, place and route, checks, packing. |
| gpuchip.ys | The Yosys script. |
| place.py, pins.tsv | Fixed positions for the 292 block RAMs and multipliers. |

## Building

Needs Yosys, nextpnr-ecp5 and ecppack (Project Trellis). RasterIX has to be checked out and patched first:

```sh
git submodule update --init --recursive
git -C external/RasterIX apply ../RasterIX.patch
bash build/build.sh
```

`git apply` prints a few warnings about trailing whitespace. They're harmless.

This takes about 10 minutes for synthesis and an hour for place and route, and
leaves `gpuchip_s11.bit` (for the config flash) and `gpuchip_s11.svf` (for JTAG) in
this directory. Both are git-ignored, and so are the logs in `work/`.

The two steps also run alone: `build.sh synth`, then `build.sh pnr SEED`.

## Timing

The GPU clock needs 66.67 MHz and the SDRAM clock 133.33 MHz. Results of six seeds:

| Seed | GPU clock | SDRAM clock |
|------|-----------|-------------|
| 11 (default) | 82.2 MHz | 158.2 MHz |
| 7 | 80.2 MHz | 166.4 MHz |
| 13 | 78.9 MHz | 158.2 MHz |
| 17 | 78.1 MHz | 176.5 MHz |
| 1 | 78.1 MHz | 185.4 MHz |
| 5 | 76.5 MHz | 162.3 MHz |

Run more than one seed after an RTL change and take the best. `build.sh` also checks two more things: that the SDRAM registers are in the pins, and that the FMC data pins switch direction fast enough. A seed that fails either is refused.

## Why the positions are fixed

The chip is 90% full. Normally, nextpnr places the block RAMs and multipliers in a way that usually doesn't route. `pins.tsv` contains the positions from a good build.

The table goes by cell name, and the names come from Yosys. If `place.py` stops because names don't match, a different Yosys version (these are from 0.52) or changed
RTL gave blocks new names. Update those lines in `pins.tsv`.

Tested with Yosys 0.52, nextpnr 0.9 and ecppack 1.4.

## Flashing

- Config flash, loaded at every power-on: `openFPGALoader -c <cable> -f gpuchip_s11.bit`
- Test load, gone after power-off: `openFPGALoader -c <cable> gpuchip_s11.svf`

ecppack is told to use the chip ID 0x01113043. The FPGA on this board reports itself
as an LFE5UM-85F and refuses a bitstream made for the plain LFE5U-85F.

The firmware checks the bitstream's interface ID at boot, so flash the two together.
See [../firmware/README.md](../firmware/README.md).
