# Licensing

This project is licensed by directory, because certain parts have different origins and
obligations.

## rtl/, build/ and the RasterIX patch - GPL-3.0-or-later

The RTL is a derivative work of [RasterIX](https://github.com/ToNi3141/RasterIX),
which is licensed GPL-3.0. Any distributed work that
uses GPL-3.0 code must be GPL-3.0-compatible itself. All the Verilog under rtl/, the build scripts under build/, and the changes in external/RasterIX.patch
are licensed GPL-3.0-or-later. The full text is in [LICENSE](LICENSE).

`SPDX-License-Identifier: GPL-3.0-or-later`

## firmware/ - GPL-3.0-or-later, except any third-party code

The firmware links RasterIX's OpenGL driver, so the program falls under GPL as well. This project's own files, in firmware/Core and others, are licensed GPL-3.0-or-later.

`SPDX-License-Identifier: GPL-3.0-or-later`

These parts keep their own licenses, each compatible with GPL:

| Files | Copyright | License |
|-------|-----------|---------|
| firmware/Drivers/STM32H7xx_HAL_Driver, and Core/Inc/stm32h7xx_hal_conf.h | STMicroelectronics | BSD-3-Clause, [text](firmware/Drivers/STM32H7xx_HAL_Driver/LICENSE.txt) |
| firmware/Drivers/CMSIS/Device/ST, firmware/startup_stm32h723xx.s, and Core/Src/system_stm32h7xx.c | STMicroelectronics | Apache-2.0, [text](firmware/Drivers/CMSIS/Device/ST/STM32H7xx/LICENSE.txt) |
| firmware/Drivers/CMSIS/Include | Arm Limited | Apache-2.0, [text](firmware/Drivers/CMSIS/LICENSE.txt) |
| firmware/Middlewares/Third_Party/FatFs, and Core/Inc/ffconf.h | ChaN, STMicroelectronics | the FatFs license at the top of ff.c; ST's additions are BSD-3-Clause |

## hardware/ - CERN-OHL-P-2.0

The PCB and KiCad design under hardware/ is independent work. It hosts the FPGA;
it is not a derivative of GPL RTL. It is licensed under CERN Open Hardware Licence Version 2, Permissive (CERN-OHL-P-2.0), so the board can be used, modified, and manufactured freely. The full text is in [hardware/LICENSE](hardware/LICENSE).

`SPDX-License-Identifier: CERN-OHL-P-2.0`

## Media

This project's own pictures (images/ and the board render in the README) are licensed CC-BY-4.0, except the three listed below.

`SPDX-License-Identifier: CC-BY-4.0`

These pictures are not covered by any license in this repository:

- images/console_running.jpg
- images/screen_closeup.jpg
- images/widescreen_frame.png

They show frames of Sonic Rush, captured from the author's own dump and drawn by this GPU. The game, its characters and its artwork belong to SEGA. The pictures are only here
to show what the hardware can draw, and no game files are included.

## Third party

RasterIX (external/RasterIX, pulled in as a submodule) is copyright ToNi3141 and
licensed GPL-3.0. See its own repository for its license and terms. This repository
only holds the changes to it, as external/RasterIX.patch.

rtl/rix/geo_fadd.v and rtl/rix/srh_xrecip.v are modified copies from ToNi3141's
[Float](https://github.com/ToNi3141/Float) library, also GPL-3.0. 

The polygon unit, edge marking and anti-aliasing (rtl/rix/ds_*.v, edge_marker.v,
aa_planes.v, and parts of the RasterIX patch) follow the software renderer of
[melonDS](https://github.com/melonDS-emu/melonDS), copyright the melonDS team and licensed GPL-3.0-or-later. They are a rewrite in Verilog, not a copy.
