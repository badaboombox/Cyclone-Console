/* Cyclone Console - memory map of the FPGA's SDRAM (16 MB, two W9864G6KH). Byte addresses. The MCU can write it through
 * the FMC bridge, but not read it.
 *
 *   0x000000-0x1FFFFF   texture pages: 512 of 4 KB, for up to 256 textures
 *   0x200000-0x3FFFFF   2D: tiles, maps, sprites
 *   0x400000-0x7FFFFF   vertices transformed once per frame and reused by the other strips
 *   0x800000-0x8FFFFF   meshes: vertex and index buffers of the geometry engine
 *   0x900000-0x9FFFFF   polygon attributes, only used when a strip needs a second pass
 *   0xA00000-0xAFFFFF   depth, likewise; from 0xA80000 the 128 KB ring of the raster queue (rtl/rix/rsq.v)
 *   0xB00000-0xBFFFFF   free
 *   0xC00000-0xEFFFFF   three colour buffers
 *   0xF00000-0xFFFFFF   sprite tiles of the readout at 0xF08000
 *
 * The same numbers are in rtl/gpu_top.v and in the Makefile (RIX_DEFS); the Makefile's are checked below. */
#ifndef SRH_SDRAM_MAP_H
#define SRH_SDRAM_MAP_H

#define SRH_SDRAM_GRAM_BASE         0x00000000u
#define SRH_SDRAM_GRAM_BYTES        0x00200000u
#define SRH_SDRAM_TEX_PAGE_BYTES    4096u
#define SRH_SDRAM_TEXTURES          256u

#define SRH_SDRAM_PPU_BASE          0x00200000u
#define SRH_SDRAM_PPU_BYTES         0x00200000u

#define SRH_SDRAM_VERTEX_BASE       0x00400000u
#define SRH_SDRAM_VERTEX_BYTES      0x00400000u

#define SRH_SDRAM_MESH_BASE         0x00800000u
#define SRH_SDRAM_MESH_BYTES        0x00100000u

#define SRH_SDRAM_STENCIL_BASE      0x00900000u   /* the attributes use RasterIX's stencil buffer */
#define SRH_SDRAM_DEPTH_BASE        0x00A00000u
#define SRH_SDRAM_RSQ_BASE          0x00A80000u
#define SRH_SDRAM_RSQ_BYTES         0x00020000u

#define SRH_SDRAM_COLOR0_BASE       0x00E00000u
#define SRH_SDRAM_COLOR1_BASE       0x00D00000u
#define SRH_SDRAM_COLOR2_BASE       0x00C00000u

#define SRH_SDRAM_OBJ_BASE          0x00F08000u

/* The driver is configured by the Makefile. Both have to agree. */
#if defined(RIX_CORE_GRAM_MEMORY_LOC)
#if (RIX_CORE_GRAM_MEMORY_LOC != SRH_SDRAM_GRAM_BASE)
#error "RIX_CORE_GRAM_MEMORY_LOC differs from srh_sdram_map.h"
#endif
#if (RIX_CORE_TEXTURE_PAGE_SIZE != SRH_SDRAM_TEX_PAGE_BYTES)
#error "RIX_CORE_TEXTURE_PAGE_SIZE differs from srh_sdram_map.h"
#endif
#if (RIX_CORE_NUMBER_OF_TEXTURE_PAGES * RIX_CORE_TEXTURE_PAGE_SIZE) != SRH_SDRAM_GRAM_BYTES
#error "RIX_CORE_NUMBER_OF_TEXTURE_PAGES differs from srh_sdram_map.h"
#endif
#if (RIX_CORE_NUMBER_OF_TEXTURES != SRH_SDRAM_TEXTURES)
#error "RIX_CORE_NUMBER_OF_TEXTURES differs from srh_sdram_map.h"
#endif
#if (RIX_CORE_COLOR_BUFFER_LOC_0 != SRH_SDRAM_COLOR0_BASE) || (RIX_CORE_COLOR_BUFFER_LOC_1 != SRH_SDRAM_COLOR1_BASE) \
    || (RIX_CORE_COLOR_BUFFER_LOC_2 != SRH_SDRAM_COLOR2_BASE)
#error "RIX_CORE_COLOR_BUFFER_LOC_0/1/2 differ from srh_sdram_map.h"
#endif
#if (RIX_CORE_DEPTH_BUFFER_LOC != SRH_SDRAM_DEPTH_BASE)
#error "RIX_CORE_DEPTH_BUFFER_LOC differs from srh_sdram_map.h"
#endif
#if (RIX_CORE_STENCIL_BUFFER_LOC != SRH_SDRAM_STENCIL_BASE)
#error "RIX_CORE_STENCIL_BUFFER_LOC differs from srh_sdram_map.h"
#endif
#endif

#endif /* SRH_SDRAM_MAP_H */
