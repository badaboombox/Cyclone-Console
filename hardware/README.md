# Hardware

The KiCad project for the Cyclone Console PCB. It's a 6-layer PCB that carries all the systems the console needs.

## Renders

<p align="center">
  <img src="renders/board_angled.png" width="80%" alt="Angled 3D render of the mainboard">
</p>
<p align="center">
  <img src="renders/board_top.png" width="49%" alt="Top view">
  <img src="renders/board_bottom.png" width="49%" alt="Bottom view">
</p>

KiCad 3D renders of the current board (top, angled, and bottom).

## Main parts

- FPGA: Lattice ECP5 LFE5U-85F-8, caBGA-381, 0.8 mm pitch. Runs the main graphics engine.
- MCU: STM32H723, LQFP144. Game logic, audio, input, and storage.
- Graphics memory: two 16-bit SDR SDRAM chips in parallel, for a 32-bit bus.
- Display: 4.3 inch 480x272 RGB (DPI) panel, with a boost-driven LED backlight.
- Storage: microSD, plus an SPI NOR flash that holds the FPGA configuration.
- MCU work RAM: QSPI PSRAM.
- Power: a single-cell 2500 mAh LiPo feeding a buck-boost 3.3 V rail, a 1.1 V core buck, a
  2.5 V aux LDO, and USB-C charging.
- Audio: stereo I2S class-D amplifiers.
- Controls: tactile D-pad, face, shoulder, and system buttons.

## Board

6-layer stackup: signal, ground, signal, ground, power, signal. The inner signal layer sits between the two ground planes and mainly carries the SDRAM and FMC buses. The board uses
an ENIG finish for the fine-pitch BGA.

146.1 x 58.4 mm, 1.6 mm thick, through-hole vias throughout with via-in-pad
under the BGA. Decoupling under the FPGA is a mix of 0201 and 0402: the 0201s go
hard against the balls where an 0402 will not fit without a compromised
connection, and 0402s sit alongside wherever there is room. Every 3V3 power ball has a
capacitor.

## Status

The first board is assembled and running. The files here are that board.

Known issues and mistakes, to be fixed in the next revision:

- The display connector sits in the middle of the board, but the panel's cable is off center. The screen ends up too far left and covers the D-pad. Better positioning required for the future.
- The charger (U11) is wired for USB mode, which limits the input to about 450 mA. The running console needs more, so the battery slowly drains even on USB. Its PROG3 pin is also tied to 5 V instead of a resistor to ground.
- The FPGA's reset pin doesn't reach the MCU, so the firmware can't reset the whole FPGA. The gateware has a soft reset for the 3D part.
- The microSD card slot is flipped.
- The D-pad and face buttons chosen are unresponsive and lack mechanical feedback. The type used for Start and Select will be used for the rest, with case buttons to improve feel.
- The volume knob reads high whenever it isn't being turned, cause unknown. The firmware sets the volume with button shortcuts instead.
- Nothing holds the display cable in place. Without a case, touching the board can make the picture flicker and cause extra damage to the FPC.
- Battery life is about 4 hours, and that's being generous. Considering Li-ion stack for second version.
- General mechanical fit isn't great. Planning to split board into multiple PCBs for cost and size flexibility. 
- Various other upgrades to the MCU side of things since RAM was a struggle
- Certain ICs need to be swapped for better variants (especially in the power domain) and memory likely relegated to 1 chip instead of 2. Need a 32-bit memory chip to retain bandwidth.

## Files

`Comp Board/` is the KiCad 10 project: schematics and PCB. Open
`Comp Board/Comp Board.kicad_pro`. It uses KiCad's own footprint and 3D model
libraries. The volume knob's 3D model isn't included.

Exported for quick viewing without KiCad:

- [schematics.pdf](schematics.pdf) - all sheets.
- [board_layout.pdf](board_layout.pdf) - all six copper layers, one per page.
- [BOM.csv](BOM.csv) - grouped bill of materials (78 items).

## License

The hardware is licensed under CERN-OHL-P-2.0 (see the LICENSE file in this
directory). The RTL under `rtl/` is licensed separately, under GPL-3.0-or-later.