# Cyclone Handheld Console

*Formerly SS Handheld Console. V1 still has the old name on it.*

An open-source handheld game console with its own graphics chip design, running on an
FPGA. It's made for DS-era games: a 2D engine and a textured 3D engine, mixed together on one 480x272 screen at 63 frames per second.


<p align="center">
  <img src="images/console_running.jpg" width="90%" alt="Caseless console PCB with its screen folded out above it, showing a captured game frame">
</p>

# UPDATE: VERSION 1 COMPLETE
Prototype board succeeded, with all main systems working. Screen's folded out in the picture since the FPC was kind of damaged, so
the D-pad and face buttons are on the other side. It's drawing one captured frame of Sonic Rush over and over at 63 fps (the readout is in the top right corner of the screen).

<table>
  <tr>
    <td width="50%"><img src="images/screen_closeup.jpg" alt="Close-up of original image of console's screen with the same frame"></td>
    <td width="50%"><img src="images/widescreen_frame.png" alt="Another frame drawn by this console's GPU in simulation"></td>
  </tr>
  <tr>
    <td>The same frame from before. The screen's cable is damaged and drops color bits so the sky has harder "steps" than it should.</td>
    <td>Another frame but generated from simulating the Verilog, and it runs on the board at 63 fps too.</td>
  </tr>
  <tr>
    <td><img src="images/panel_texture_test.jpg" alt="Photo of the console's screen showing a textured cube, rotated rings and a water layer"></td>
    <td><img src="images/cubes_576.png" alt="A wall of 576 shaded cubes"></td>
  </tr>
  <tr>
    <td>Texture test on the console screen in September 2026: textured background with a cube, 24 rotated see-through rings and a water layer. The scene is moving, so some edges are doubled in the picture.</td>
    <td>Load test: 576 cubes, 6,912 triangles per frame, and it locks 63 fps on the board. This picture comes from simulating the Verilog.</td>
  </tr>
</table>

The 3D engine draws all four scenes. That includes the 2D layers of the game frames, which
are textured quads in this test. The small readout in the corner is from the 2D engine.

> **About the game frames:** they were captured from my own cartridge dump of the game and
> are here only to show what the hardware can draw.
> This repository contains no game files, ROMs or assets. Sonic Rush and its
> characters belong to SEGA. This project isn't affiliated with or endorsed by SEGA or
> Nintendo. No Nintendo BIOS data is in any of the firmware either.

## How it works

This console utilizes a dual-chip system:

The Lattice ECP5 FPGA (LFE5U-85F) is the graphics processing unit:

- 2D: four background layers, 256 sprites, windows, blending, and per-line scrolling.
- 3D: vertex transform, clipping, perspective-correct textures, edge marking, and
  anti-aliasing. It renders 320x192 and is scaled up to the panel.
- 32-bit SDRAM for textures, models and frames, and the output to the screen.

The STM32H723 MCU does everything else: game logic, sound, buttons,
storage and power. It sends draw commands to the FPGA over a parallel FMC bus. Models sit in
the FPGA's memory, so moving one only requires a single matrix on the CPU's part.

The 3D engine is built on [RasterIX](https://github.com/ToNi3141/RasterIX), with its
own geometry and polygon units on the frontend (see [Credits](#credits)).

## Status

V1 Prototype is assembled and stable, and has served its purpose extremely well. Working:

- 2D and 3D together at 63.43 fps, the panel's full refresh rate
- Stereo sound: 16 channels mixed at 32 kHz
- SD card, battery gauge, brightness, power button and low-battery shutdown

Not Working:
- Physically misaligned screen due to miscalculations surrounding the screen's FPC
- Volume Potentiometer misreadings
- Non-ideal D-pad and face buttons
- Short ~4 hour battery life in the best case
- SD card slot flipped
- All physical issues are listed in
  [hardware/README.md](hardware/README.md), with a second revision being planned.

FPGA is almost full: 90% logic use, 89% of block RAM and 67% of
multipliers. Despite that, timing's still got a ton of headroom:

| Clock | Runs at | This build passes timing at |
|-------|---------|-----------------------------|
| GPU | 66.67 MHz | 82 MHz |
| SDRAM | 133.33 MHz | 158 MHz |

## The Board

<p align="center">
  <img src="hardware/renders/board_angled.png" width="85%" alt="3D render of the Cyclone Console mainboard">
</p>

A 6-layer PCB designed in KiCad with the FPGA, MCU, SDRAM, a 4.3 inch panel, microSD, USB-C charging, stereo speakers and the controls. The schematics,
layout, parts list and known mistakes are in [hardware/](hardware/).

## Building

The FPGA side uses open tools only: Yosys, nextpnr-ecp5 and ecppack. The firmware needs
`arm-none-eabi-gcc` and `make`.

```sh
git clone --recursive https://github.com/badaboombox/SS-Handheld-Console
cd SS-Handheld-Console
git -C external/RasterIX apply ../RasterIX.patch

bash build/build.sh      # the bitstream, ~1 hour
make -C firmware         # the firmware
```

Flashing and details: [build/README.md](build/README.md) and
[firmware/README.md](firmware/README.md).

## Repository Items

| Path | Contents |
|------|----------|
| [rtl/](rtl/) | Verilog: 2D engine, 3D geometry and polygon units, SDRAM controller, bus link, screen output. |
| [firmware/](firmware/) | MCU side: board drivers, sound mixer, OpenGL driver, demo. |
| [hardware/](hardware/) | The KiCad project. |
| [build/](build/) | The bitstream build script. |
| [external/](external/) | RasterIX as a submodule, and this project's changes to it as one patch. |
| [images/](images/) | Repository pictures. |

## AI DISCLAIMER

AI was used to assist in writing READMEs and writing testbenches and mutant cases for RTL (not included here). For the most part, it was checking my work and was mainly responsible for various bug fixes, monitoring vendor patches, and documentation. Most comments you will see within firmware and RTL are in fact written by AI. I've double checked them for accuracy, so they **should** be accurate. The system architecture and numerous other frameworks were designed by me.

## Credits

The 3D rasterizer is built on [RasterIX](https://github.com/ToNi3141/RasterIX) by
ToNi3141, an open-source OpenGL ES style rasterizer (GPL-3.0). Huge thanks to ToNi3141, since the existence of this is what made this project possible.

The polygon rules follow the software renderer of
[melonDS](https://github.com/melonDS-emu/melonDS) (GPL-3.0-or-later), and most of what is known about DS hardware comes from
[GBATEK](https://problemkaputt.de/gbatek.htm).

## License

- rtl/, build/, firmware/ and the RasterIX patch: GPL-3.0-or-later. The Verilog builds
  on RasterIX and the firmware links its driver, so both inherit its terms.
- hardware/: CERN-OHL-P-2.0, a permissive open-hardware license.
- The pictures: CC-BY-4.0, except the three that show Sonic Rush, which aren't mine to license.

[LICENSING.md](LICENSING.md) explains everything, including third-party code.
