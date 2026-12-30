/* Cyclone Console - status readout in the top-right corner, three right-aligned lines:
 *   "3.71V"    battery: yellow below 3.50 V, red below 3.30 V
 *   "43°C"     MCU temperature: yellow above 85 C, red above 105 C
 *   "63.4FPS"  3D frames per second: yellow below 60, red below 30
 *
 * Drawn with 8x8 sprites. Reserved for it: sprite tiles 993-1023, OBJ palettes 13-15, OAM entries 235-255 (and 200-222
 * while one of the texts below is up).
 *
 * "FPGA ID nnnn / NEED nnnn": the bitstream does not match this firmware (interface ID).
 * "LOW BATTERY" for 3 s every 30 s; "LOW BATTERY / POWER OFF" for 3 s before the board switches itself off.
 *
 * Debugger: g_hud_on = bit 0 battery, bit 1 temperature, bit 2 frame rate. g_hud_mv / g_hud_tc / g_hud_fps override the
 * shown value (0 = live).
 */
#ifndef SRH_HUD_H
#define SRH_HUD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_HUD_TILE0   993U    /* first glyph tile, in the sprite tileset (32-byte units) */
#define SRH_HUD_GLYPHS  31U
#define SRH_HUD_OAM0    235U    /* 21 entries 235..255: 3 lines x 7 */

/* glyph g's row r (0..7) as a 4 bpp tile word: pixel x in bits [4x+3:4x], colour 1 = text, 2 = shadow, 0 clear.
 * srh_fpga.c uploads these at boot with the display off (the SDRAM upload port drops words while the PPU fetches). */
uint32_t SrhHud_TileWord(uint32_t g, uint32_t r);
/* OBJ palettes 13-15 (white / yellow / red text over a black shadow). Display off (palette writes are immediate). */
void     SrhHud_UploadPalettes(void);
/* the display control word with the sprite layer on (the readout needs it; with every other OAM entry clear nothing
 * else draws) */
uint16_t SrhHud_Ctrl(uint16_t ctrl);
/* main loop, right after the vblank wait: rewrites the OAM entries when a line's text or colour changes (and every
 * ~1 s, in case a scene overwrote them) */
void     SrhHud_Frame(uint32_t vblank);
/* main loop, right after SrhHud_Frame, only while refused: writes the refusal text (OAM 200-222) at the first call and
 * every ~1 s after. have / need = the FPGA's interface ID and the expected one. */
void     SrhHud_Refusal(uint32_t vblank, uint32_t have, uint32_t need);

/* main loop, right after SrhHud_Frame, not while refused: msg = SRH_BATT_MSG_* (srh_batt.h). Writes OAM 200-222 when the
 * notice changes and every ~1 s while one is up; clears them when it ends. */
void     SrhHud_Battery(uint32_t vblank, uint32_t msg);

extern volatile uint32_t g_hud_on;
extern volatile uint32_t g_hud_mv;
extern volatile int32_t  g_hud_tc;
extern volatile uint32_t g_hud_fps;
extern volatile uint32_t g_hud_shown_mv;
extern volatile uint32_t g_hud_state;
extern volatile uint32_t g_hud_writes;

#ifdef __cplusplus
}
#endif

#endif /* SRH_HUD_H */
