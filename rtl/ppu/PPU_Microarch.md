# 2D PPU (Pixel Processing Unit) microarchitecture

The PPU renders one scanline at a time into a line buffer, which the scanout block
then streams to the panel. It draws four background layers (text or affine) and
sprites, composites them by priority with alpha blending, and mixes in the 3D
color buffer as another layer.

## Pipeline

All the renderers run concurrently for a given line. They share a single memory
port through a fixed-priority arbiter and a shared cache, so the per-line cost is
bounded by memory instead of the number of layers.

- The background renderers (text and affine) each produce one layer's pixels for
  the line.
- The sprite renderer scans the OAM for sprites on this line and plots them into
  a sprite line buffer.
- The 3D fetch unit reads the 3D color buffer for the line. It bypasses the cache,
  since that buffer is written once per frame and would only take up cache space.
- The compositor resolves all the sources by priority, applies windows, blending
  and brightness, and writes the final RGB565 pixel.

A line has to be done within 55 microseconds, the panel's line time.

Register changes are held back until the next frame, so nothing tears. The palette,
OAM and matrix ports take effect at once.

## Backgrounds

- Text layers: 64x64 tilemaps of 8x8 tiles, fine x and y scroll, horizontal and
  vertical flip.
- Affine layers: layers 2 and 3 can switch to affine mode. An s8.8 matrix steps
  through the same 512x512 pixel world, so it can rotate and scale.
- Tiles are 4bpp with 16 palettes, or 8bpp. With extended palettes, an 8bpp map entry
  also picks one of four 256-color banks.
- Layers wrap at the edges, or are transparent outside the map.
- Per-line table: a layer can take its scroll (text) or origin (affine) from a table
  in SDRAM, one entry per line, for wave and heat effects.

## Sprites

- 256-entry OAM, written over a register port.
- Up to 128 sprites per line.
- Square, wide and tall shapes from 8x8 to 64x64, 1D tile mapping, horizontal and
  vertical flip, 4bpp or 8bpp.
- X wraps in a 1024-wide space, so sprites clip cleanly off either edge.
- First writer wins per pixel, in OAM order, and a sprite beats a background at
  equal priority.
- Affine sprites use a 32-entry matrix table and GBA-style inverse mapping, with an
  optional double-size area.
- Semi-transparent sprites blend with what is below them.

## 3D layer

The 3D image is 320x192. It's scaled to the full 480x272 with a bilinear filter and
gets a priority like any other layer.

In DS mode (`t3d_ds`) the buffer is RGB555 plus one flag per pixel. The flag marks
edges with nothing behind them in the 3D scene, and those pixels blend with the 2D
layer below. That's how anti-aliasing works across the 3D and 2D border.

## Compositor

- Per-pixel priority resolve across the four backgrounds, the sprite layer, and the
  3D layer.
- Alpha blending with a global eva and evb pair (in sixteenths), a per-source enable,
  and an optional mask for what may be blended onto.
- Two rectangular windows that choose the visible layers inside and outside.
- Lighten and darken effects per layer, and a brightness fade for everything.

## Formats

- Tilemap entry (16 bits): bits 9:0 tile index, bit 10 hflip, bit 11 vflip, bits
  15:12 palette.
- 4bpp tile: 8 rows of one 32-bit word, one pixel per nibble, left pixel in the low
  nibble before flipping. 8bpp tiles have two words per row.
- Color 0 of each palette is transparent.
- Each background layer and the sprites have their own palette of 1,024 entries.
- Line-buffer color is RGB565.

## Files

| File | Role |
|------|------|
| ppu_top.v | Line sequencer, 3D upscaler, and compositor. |
| ppu_bg_line.v | Text background scanline renderer. |
| ppu_bg_affine_line.v | Affine background scanline renderer. |
| ppu_line_tab.v | Per-line scroll table fetch. |
| ppu_spr_line.v | Sprite scanline renderer: OAM scan, plotting, affine sprites. |
| ppu_arbiter.v | Fixed-priority memory arbiter. |
| ppu_cache.v | Shared read cache, 16 KB, 4-way, flushed at frame start. |
| ppu_t3d_fetch.v | 3D color-buffer line fetch (bypasses the cache). |

The register map is at the top of [../fmc/gpu_regfile.v](../fmc/gpu_regfile.v).
