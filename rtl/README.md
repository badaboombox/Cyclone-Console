# RTL

All the Verilog for the Cyclone Console's graphics engine. It targets a Lattice ECP5 (LFE5U-85F) and builds with Yosys and nextpnr.

## Top level

- `gpu_chip.v` is the board and synthesis top. It wraps the SoC, brings out the real chip pins (SDRAM, FMC, panel, clock, reset), sets up the PLL, and forwards the SDRAM clock through an ODDR. This gets synthesized into a bitstream.
- `gpu_top.v` is the SoC. It ties together the 2D PPU, the 3D core, the SDRAM subsystem, and the FMC bridge, along with the framebuffer swap logic.
- `gpu_chip.lpf` holds the pin constraints (ball assignments and IO standards) for the CABGA381 package.
- `clkgen.v` sets up the ECP5 PLL: one 50 MHz reference in, a 66.67 MHz GPU clock and a 133.33 MHz SDRAM clock out.

## Blocks

| Path | What it does |
|------|--------------|
| ppu/ | 2D tile and sprite PPU: text and affine backgrounds, sprites, windows, blending, and the 3D layer. See [ppu/PPU_Microarch.md](ppu/PPU_Microarch.md). |
| rix/ | This project's side of the 3D pipeline, around and inside RasterIX. See below. |
| sdram/ | 32-bit SDR SDRAM controller (init, refresh, burst-8), an AXI bridge, the client mux, and the clock crossing that puts the controller in its 133 MHz domain. |
| fmc/ | The STM32 FMC parallel-bus slave and the register file it drives. The register map is at the top of `gpu_regfile.v`. |
| scanout/ | DPI/RGB panel timing generator (480x272, sync and DE, RGB888 out). |

## The 3D pipeline

The rasterizer core is RasterIX, a submodule at `external/RasterIX` with this
project's changes in `external/RasterIX.patch`. `gpu_top` instantiates it. The blocks in rix/ replace its triangle setup for faster quads.

| Files | What they do |
|-------|--------------|
| geo_engine.v, geo_fetch.v, geo_xform.v | Geometry engine: reads meshes from SDRAM and transforms them. |
| tsu_cmd.v, ds_pack.v | Command unit: turns draw commands into polygons for the unit below. |
| ds_raster.v, ds_poly.v, ds_vtx.v, ds_clip.v, ds_walk.v, ds_attr.v | Polygon unit: clips triangles and quads and walks them pixel by pixel with integer rounding. |
| edge_marker.v, aa_planes.v | Edge marking and anti-aliasing. |
| srh_wenc.v, srh_xrecip.v | W-buffer depth, and the reciprocal for perspective correction. |
| rsq.v | A long queue in SDRAM, so geometry can run ahead of rasterizing. |
| t3d_swap.v | Triple buffering of the 3D layer. |
| ds_div.v, ds_idiv.v, geo_fadd.v, srh_ffloor.v, srh_fifo.v, srh_rst_rep.v | Small parts. |

The polygon unit, edge marking and anti-aliasing follow the rules of
[melonDS](https://github.com/melonDS-emu/melonDS)'s software renderer
(GPL-3.0-or-later), rewritten as pipelined hardware. Other behaviors come from
[GBATEK](https://problemkaputt.de/gbatek.htm).

## Clock domains

- GPU domain (66.67 MHz): the PPU, the 3D core, compositing, and scanout.
- SDRAM domain (133.33 MHz, exactly twice the GPU clock): the SDRAM controller,
  reached from the GPU domain through async FIFOs.

## Building

See [../build/README.md](../build/README.md).

## Style

The RTL is written to synthesize cleanly with Yosys: Verilog-2005, memories as plain arrays, no empty for-loop increments, and simulation-only code guarded by
`ifdef SIMULATION`.
