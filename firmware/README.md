# Firmware

The STM32H723 side of the console: boot, board drivers, sound, and the OpenGL driver that feeds the FPGA. 

## Building

Needs `arm-none-eabi-gcc`, `make`, and the RasterIX submodule with this project's
patch applied:

```sh
git submodule update --init --recursive
git -C external/RasterIX apply ../RasterIX.patch
cd firmware
make -j8
```

That gives `build/firmware.elf`, `.bin` and `.hex`. Tested with GNU Arm 15.2 under
Git Bash on Windows. Three linker notes about `_read`, `_write`, etc. are normal: the C library asks for a file system that isn't there.

`make EXTRA_DEFS="-DSRH_BOOT_CUBE_N=16"` starts the demo with 16 cubes instead of
one (up to 576).

## Flashing

Over the SWD header with any STM32 tool, for example:

```sh
STM32_Programmer_CLI -c port=SWD mode=UR -w build/firmware.hex -v -rst
```

The firmware and the bitstream have to match. At boot the firmware reads an
interface ID from the FPGA (`SRH_INTERFACE_ID` in `rtl/fmc/fmc_bridge.v`), and with
the wrong one it draws nothing and shows both IDs on screen instead.

## Operation

- Waits for the FPGA to load its bitstream, checks the bus, and starts the display.
- Draws through [RasterIX](https://github.com/ToNi3141/RasterIX)'s OpenGL ES 1.x
  style driver. Frames go to the FPGA by DMA. Vertices can be stored and transformed in the FPGA's SDRAM, so the CPU only sends a matrix.
- Mixes 16 sound channels similar to the DS sound unit (PCM8, PCM16, ADPCM, square waves, noise) to stereo I2S at 32 kHz.
- Reads the buttons, the battery, the chip temperature and the SD card (FatFs).
- Shuts down in order when the power button is pressed or the battery is empty, and
  restarts through a watchdog if the main loop hangs.

## Controls

Hold Select and press:

| Key | Action |
|-----|--------|
| Up / Down | brightness |
| Left / Right | volume |
| X | relight backlight |
| Y | mute |

The volume is currently capped at -25 dB. The volume knob is off by default (`SRH_SND_KNOB`) because it doesn't read
reliably on V1.

The demo makes no sound by itself. The mixer plays what a program writes to its channels, and test tones and sound banks can be started from a debugger (`g_aud_cmd`
in `srh_audio.h`, `g_snd_cmd` in `srh_snd.h`).

## Table of Contents

| File | What it does |
|------|--------------|
| main.c | Boot sequence, clocks, main loop. |
| rixgl_glue.cpp, FMCBusConnector.hpp | The OpenGL driver and demo. |
| srh_frame.c | Vsync, frame pacing, frame rate. |
| srh_fpga.c, srh_fmc.c | The FPGA link: ready check, interface ID, bus timing, registers. |
| srh_geo.h | Vertex format and mesh upload for the geometry engine. |
| srh_sdram_map.h | Memory map of the FPGA's SDRAM. |
| srh_hud.c | Battery, temperature and frame rate readout, and the notices. |
| srh_snd.c, srh_audio.c, srh_vol.c | Sound mixer, I2S output, volume. |
| srh_btn.c | Buttons and Select shortcuts. |
| srh_power.c, srh_batt.c, srh_analog.c | Power button, low battery, ADC readings. |
| srh_backlight.c | Backlight dimming. |
| srh_sd.c | SD card and file loading. |
| srh_psram.c, srh_arena.c, srh_sram.c | External PSRAM and its allocator, internal SRAM. |
| srh_mpu.c, srh_system.c, srh_wdg.c | Memory protection, fault handling, stack check, watchdog. |
| Drivers/, Middlewares/ | ST HAL, CMSIS and FatFs, unchanged. |

Variables starting with `g_` are meant to be read and some written by a debugger while the board runs.

## Warnings

- The settings under "RasterIX driver" in the `Makefile` must match `rtl/gpu_top.v`.
  A mismatch isn't a build error, it's a broken picture.
- The SDRAM behind the FPGA can be written over the bus but not read back.
- Don't link with `--gc-sections`. It drops the display list buffers.
- The watchdog pauses while a debugger halts the CPU, but STM32CubeProgrammer turns that off when it connects. After using it, reset the board before halting it with another debugger, or the watchdog resets it half a second later.

## License

GPL-3.0-or-later, because it links RasterIX's driver. ST's and ChaN's files keep
their own licenses. See [../LICENSING.md](../LICENSING.md).
