/* Cyclone Console - status readout in the top-right corner (battery, temperature, frame rate), the wrong-bitstream text and
 * the low-battery notices. See srh_hud.h.
 */
#include "srh_hud.h"
#include "srh_batt.h"

/* REGS window (rtl/fmc/gpu_regfile.v): byte address = register x 2 */
#define HUD_REG_PAL_ADDR   ((volatile uint16_t *)0x60000080U)   /* 0x40 {bank[1:0], colour[7:0]} */
#define HUD_REG_PAL_DATA   ((volatile uint16_t *)0x60000082U)   /* 0x41 auto-increment */
#define HUD_REG_OAM_ADDR   ((volatile uint16_t *)0x60000084U)   /* 0x42 32-bit word index (entry x 2) */
#define HUD_REG_OAM_DATA   ((volatile uint16_t *)0x60000086U)   /* 0x43 lo / hi halves, auto-increment */
#define HUD_REG_PAL_TGT    ((volatile uint16_t *)0x60000092U)   /* 0x49 {obj, bg3, bg2, bg1, bg0}, reset 0x1F */
#define HUD_CTRL_SPR_EN    (1U << 4)
#define HUD_CTRL_DISPLAY   (1U << 8)

#define HUD_PAL0           13U          /* OBJ palettes 13 white, 14 yellow, 15 red */
#define HUD_X_RIGHT        476          /* lines end 4 px from the 480-wide panel's right edge */
#define HUD_Y0             3U           /* first line; lines 9 px apart */
#define HUD_LINE_PITCH     9U
#define HUD_REFRESH        64U          /* frames: rewrite anyway (a scene may have overwritten the entries) */
#define HUD_LOW_MV         3500U        /* srh_analog.c VBAT_LOW_MV / VBAT_CRIT_MV, for the g_hud_mv override */
#define HUD_CRIT_MV        3300U
#define HUD_WARN_C         85           /* srh_analog.c TJ_WARN_C / TJ_CRIT_C, for the g_hud_tc override */
#define HUD_CRIT_C         105
#define HUD_FPS_LOW_X100   6000U        /* white at 60.0 fps and up, yellow below, red below 30.0 */
#define HUD_FPS_CRIT_X100  3000U

volatile uint32_t g_hud_on = 7U;
volatile uint32_t g_hud_mv = 0U;
volatile int32_t  g_hud_tc = 0;
volatile uint32_t g_hud_fps = 0U;
volatile uint32_t g_hud_shown_mv = 0U;
volatile uint32_t g_hud_state = 0U;
volatile uint32_t g_hud_writes = 0U;

extern volatile uint32_t g_vbat_filt_mv;   /* srh_analog.c: filtered battery mV (~1 Hz) */
extern volatile uint32_t g_vbat_low;
extern volatile uint32_t g_vbat_crit;
extern volatile uint32_t g_vbat_err;
extern volatile int32_t  g_tj_filt_c;      /* srh_analog.c: filtered MCU junction temperature, C */
extern volatile uint32_t g_tj_warn;
extern volatile uint32_t g_tj_crit;
extern volatile uint32_t g_vol_err;        /* ADC3 (the temperature sensor's ADC) */
extern volatile uint32_t g_fps_x100;       /* srh_frame.c: 3D frames shown per second x 100 (~1 Hz) */

/* 5 x 7 glyphs, one byte per row, bit 4 = the leftmost column */
enum { G_DOT = 10, G_V = 11, G_DASH = 12, G_DEG = 13, G_C = 14, G_F = 15, G_P = 16, G_S = 17,
       G_G = 18, G_A = 19, G_I = 20, G_D = 21, G_N = 22, G_E = 23,
       G_L = 24, G_W = 25, G_B = 26, G_T = 27, G_R = 28, G_Y = 29, G_O = 30, G_SPACE = 0xFE, G_NONE = 0xFF };
static const uint8_t k_glyph[SRH_HUD_GLYPHS][7] = {
    { 0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E },   /* 0 */
    { 0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E },   /* 1 */
    { 0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F },   /* 2 */
    { 0x1F, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0E },   /* 3 */
    { 0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02 },   /* 4 */
    { 0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E },   /* 5 */
    { 0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E },   /* 6 */
    { 0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08 },   /* 7 */
    { 0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E },   /* 8 */
    { 0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C },   /* 9 */
    { 0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18 },   /* . (columns 0-1) */
    { 0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04 },   /* V */
    { 0x00, 0x00, 0x00, 0x0E, 0x00, 0x00, 0x00 },   /* - */
    { 0x08, 0x14, 0x08, 0x00, 0x00, 0x00, 0x00 },   /* degree sign (columns 0-2) */
    { 0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E },   /* C */
    { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10 },   /* F */
    { 0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10 },   /* P */
    { 0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E },   /* S */
    { 0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F },   /* G */
    { 0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11 },   /* A */
    { 0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E },   /* I */
    { 0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C },   /* D */
    { 0x11, 0x11, 0x19, 0x15, 0x13, 0x11, 0x11 },   /* N */
    { 0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F },   /* E */
    { 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F },   /* L */
    { 0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A },   /* W */
    { 0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E },   /* B */
    { 0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04 },   /* T */
    { 0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11 },   /* R */
    { 0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04 },   /* Y */
    { 0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E },   /* O (the digit 0 has a slash) */
};

/* pen advance: a glyph is 5 columns + its shadow column; '.' is 2 + shadow, the degree sign 3 + shadow */
static uint32_t advance(uint32_t g) { return (g == (uint32_t)G_DOT) ? 3U : ((g == (uint32_t)G_DEG) ? 4U : 6U); }

static uint32_t ink(uint32_t g, int r, int x)
{
    if ((g >= SRH_HUD_GLYPHS) || (r < 0) || (r > 6) || (x < 0) || (x > 4)) return 0U;
    return ((uint32_t)k_glyph[g][r] >> (4 - x)) & 1U;
}

uint32_t SrhHud_TileWord(uint32_t g, uint32_t r)
{
    uint32_t w = 0U;
    for (int x = 0; x < 8; x++)
    {
        uint32_t c = 0U;
        if (ink(g, (int)r, x)) c = 1U;                        /* text */
        else if (ink(g, (int)r - 1, x - 1)) c = 2U;           /* drop shadow, one pixel down-right */
        w |= c << (4 * x);
    }
    return w;
}

void SrhHud_UploadPalettes(void)
{
    static const uint16_t text[3] = { 0xFFFFU, 0xFFE0U, 0xF800U };   /* RGB565 white, yellow, red */
    *HUD_REG_PAL_TGT = 0x10U;                                       /* the OBJ palette only */
    *HUD_REG_PAL_ADDR = (uint16_t)(HUD_PAL0 * 16U);                 /* bank 0, palettes 13..15 */
    for (uint32_t p = 0U; p < 3U; p++)
        for (uint32_t i = 0U; i < 16U; i++)
            *HUD_REG_PAL_DATA = (i == 1U) ? text[p] : ((i == 2U) ? (uint16_t)0x0841U : (uint16_t)0x0000U);
    *HUD_REG_PAL_TGT = 0x1FU;                                       /* back to the reset value: every palette */
}

uint16_t SrhHud_Ctrl(uint16_t ctrl)
{
    return (ctrl & HUD_CTRL_DISPLAY) ? (uint16_t)(ctrl | HUD_CTRL_SPR_EN) : ctrl;
}

static void oamWrite(uint32_t entry, uint32_t w0, uint32_t w1)
{
    *HUD_REG_OAM_ADDR = (uint16_t)(entry * 2U);
    *HUD_REG_OAM_DATA = (uint16_t)(w0 & 0xFFFFU);
    *HUD_REG_OAM_DATA = (uint16_t)(w0 >> 16);
    *HUD_REG_OAM_DATA = (uint16_t)(w1 & 0xFFFFU);
    *HUD_REG_OAM_DATA = (uint16_t)(w1 >> 16);
}

/* one line: its glyphs (G_NONE-padded) and colour */
#define HUD_LINE_MAX 7U
struct HudLine { uint8_t g[HUD_LINE_MAX]; uint8_t state; };

/* decimal digits of v (v < 1000) into g at *n, without leading zeros */
static void digits(uint8_t* g, uint32_t* n, uint32_t v)
{
    if (v >= 100U) g[(*n)++] = (uint8_t)(v / 100U);
    if (v >= 10U) g[(*n)++] = (uint8_t)((v / 10U) % 10U);
    g[(*n)++] = (uint8_t)(v % 10U);
}

static void lineBattery(struct HudLine* L)
{
    const uint32_t forced = g_hud_mv;
    const uint32_t valid = (forced != 0U) || ((g_vbat_err == 0U) && (g_vbat_filt_mv != 0U));
    const uint32_t mv = (forced != 0U) ? forced : g_vbat_filt_mv;
    if (forced != 0U) L->state = (uint8_t)((mv < HUD_CRIT_MV) ? 2U : ((mv < HUD_LOW_MV) ? 1U : 0U));
    else L->state = (uint8_t)((g_vbat_crit != 0U) ? 2U : ((g_vbat_low != 0U) ? 1U : 0U));
    if (valid)
    {
        uint32_t cv = (mv + 5U) / 10U;   /* "d.ddV", 10 mV steps */
        if (cv > 999U) cv = 999U;
        L->g[0] = (uint8_t)(cv / 100U);
        L->g[2] = (uint8_t)((cv / 10U) % 10U);
        L->g[3] = (uint8_t)(cv % 10U);
    }
    else
    {
        L->g[0] = G_DASH;
        L->g[2] = G_DASH;
        L->g[3] = G_DASH;
    }
    L->g[1] = G_DOT;
    L->g[4] = G_V;
    g_hud_shown_mv = valid ? mv : 0U;
}

static void lineTemp(struct HudLine* L)
{
    const int32_t forced = g_hud_tc;
    int32_t c = (forced != 0) ? forced : g_tj_filt_c;
    uint32_t n = 0U;
    if (forced != 0) L->state = (uint8_t)((c > HUD_CRIT_C) ? 2U : ((c > HUD_WARN_C) ? 1U : 0U));
    else L->state = (uint8_t)((g_tj_crit != 0U) ? 2U : ((g_tj_warn != 0U) ? 1U : 0U));
    if ((forced == 0) && (g_vol_err != 0U))
    {
        L->g[n++] = G_DASH;
        L->g[n++] = G_DASH;
    }
    else
    {
        if (c < 0) { L->g[n++] = G_DASH; c = -c; }
        if (c > 199) c = 199;
        digits(L->g, &n, (uint32_t)c);
    }
    L->g[n++] = G_DEG;
    L->g[n++] = G_C;
}

static void lineFps(struct HudLine* L)
{
    const uint32_t x100 = (g_hud_fps != 0U) ? g_hud_fps : g_fps_x100;
    uint32_t f10 = (x100 + 5U) / 10U;   /* "dd.dFPS" */
    if (f10 > 9999U) f10 = 9999U;
    uint32_t n = 0U;
    L->state = (uint8_t)((x100 < HUD_FPS_CRIT_X100) ? 2U : ((x100 < HUD_FPS_LOW_X100) ? 1U : 0U));
    digits(L->g, &n, f10 / 10U);
    L->g[n++] = G_DOT;
    L->g[n++] = (uint8_t)(f10 % 10U);
    L->g[n++] = G_F;
    L->g[n++] = G_P;
    L->g[n++] = G_S;
}

void SrhHud_Frame(uint32_t vblank)
{
    static struct HudLine s_prev[3];
    static uint32_t s_prevOn = 0xFFFFFFFFU, s_last = 0U;
    struct HudLine L[3];
    for (uint32_t i = 0U; i < 3U; i++)
    {
        for (uint32_t k = 0U; k < HUD_LINE_MAX; k++) L[i].g[k] = G_NONE;
        L[i].state = 0U;
    }
    const uint32_t on = g_hud_on & 7U;
    lineBattery(&L[0]);
    lineTemp(&L[1]);
    lineFps(&L[2]);
    uint32_t same = (on == s_prevOn) && ((vblank - s_last) < HUD_REFRESH);
    for (uint32_t i = 0U; same && (i < 3U); i++)
    {
        if (L[i].state != s_prev[i].state) same = 0U;
        for (uint32_t k = 0U; k < HUD_LINE_MAX; k++)
            if (L[i].g[k] != s_prev[i].g[k]) same = 0U;
    }
    if (same) return;
    for (uint32_t i = 0U; i < 3U; i++) s_prev[i] = L[i];
    s_prevOn = on;
    s_last = vblank;
    g_hud_writes++;
    g_hud_state = (uint32_t)L[0].state | ((uint32_t)L[1].state << 4) | ((uint32_t)L[2].state << 8);
    /* line i takes entries SRH_HUD_OAM0 + 7 i ..; shown lines stack from the top, right-aligned */
    uint32_t y = HUD_Y0;
    for (uint32_t i = 0U; i < 3U; i++)
    {
        const uint32_t e0 = SRH_HUD_OAM0 + HUD_LINE_MAX * i;
        if (!(on & (1U << i)))
        {
            for (uint32_t k = 0U; k < HUD_LINE_MAX; k++) oamWrite(e0 + k, 0U, 0U);   /* disabled */
            continue;
        }
        uint32_t width = 1U;   /* the last shadow column */
        for (uint32_t k = 0U; (k < HUD_LINE_MAX) && (L[i].g[k] != G_NONE); k++) width += advance(L[i].g[k]);
        uint32_t x = (uint32_t)HUD_X_RIGHT - width;
        for (uint32_t k = 0U; k < HUD_LINE_MAX; k++)
        {
            if (L[i].g[k] == G_NONE)
            {
                oamWrite(e0 + k, 0U, 0U);
                continue;
            }
            const uint32_t w0 = (x & 0x3FFU) | ((y & 0x1FFU) << 10) | (1UL << 23) | ((HUD_PAL0 + L[i].state) << 26);
            oamWrite(e0 + k, w0, SRH_HUD_TILE0 + L[i].g[k]);
            x += advance(L[i].g[k]);
        }
        y += HUD_LINE_PITCH;
    }
}

/* ---- the refusal text (srh_hud.h) ---- */
#define HUD_REF_OAM0   200U   /* line 1: 13 entries 200..212; line 2: 10 entries 213..222 */
#define HUD_REF_Y0     124U   /* line 1's top; line 2 12 px lower: the pair sits in the middle of the 272 lines */
#define HUD_PANEL_W    480U
#define HUD_SPACE_W    4U     /* a word gap: pen advance only, no sprite */

/* v in decimal, at least 4 digits (zero-padded), into g at n; returns the new n */
static uint32_t digits4(uint8_t* g, uint32_t n, uint32_t v)
{
    uint8_t t[5];
    uint32_t k = 0U;
    if (v > 99999U) v = 99999U;
    do { t[k++] = (uint8_t)(v % 10U); v /= 10U; } while (v != 0U);
    while (k < 4U) t[k++] = 0U;
    while (k != 0U) g[n++] = t[--k];
    return n;
}

/* one centred line of n glyphs (G_SPACE = a gap) in OAM entries e0 .. e0 + slots - 1 (the unused ones cleared) */
static void refusalLine(uint32_t e0, uint32_t slots, const uint8_t* g, uint32_t n, uint32_t y, uint32_t pal)
{
    uint32_t width = 1U;   /* the last shadow column */
    for (uint32_t k = 0U; k < n; k++) width += (g[k] == G_SPACE) ? HUD_SPACE_W : advance(g[k]);
    uint32_t x = (HUD_PANEL_W - width) / 2U;
    for (uint32_t k = 0U; k < slots; k++)
    {
        if ((k >= n) || (g[k] == G_SPACE))
        {
            oamWrite(e0 + k, 0U, 0U);
            if (k < n) x += HUD_SPACE_W;
            continue;
        }
        const uint32_t w0 = (x & 0x3FFU) | ((y & 0x1FFU) << 10) | (1UL << 23) | (pal << 26);
        oamWrite(e0 + k, w0, SRH_HUD_TILE0 + g[k]);
        x += advance(g[k]);
    }
}

void SrhHud_Refusal(uint32_t vblank, uint32_t have, uint32_t need)
{
    static uint32_t s_last = 0U, s_shown = 0U;
    if (s_shown && ((vblank - s_last) < HUD_REFRESH)) return;
    s_shown = 1U;
    s_last = vblank;
    uint8_t a[13], b[10];
    uint32_t na = 0U, nb = 0U;
    a[na++] = G_F; a[na++] = G_P; a[na++] = G_G; a[na++] = G_A; a[na++] = G_SPACE;
    a[na++] = G_I; a[na++] = G_D; a[na++] = G_SPACE;
    na = digits4(a, na, have);   /* "FPGA ID " + 4..5 digits = 13 at most */
    b[nb++] = G_N; b[nb++] = G_E; b[nb++] = G_E; b[nb++] = G_D; b[nb++] = G_SPACE;
    nb = digits4(b, nb, need);   /* "NEED " + 4..5 digits = 10 at most */
    refusalLine(HUD_REF_OAM0, 13U, a, na, HUD_REF_Y0, HUD_PAL0 + 2U);          /* red */
    refusalLine(HUD_REF_OAM0 + 13U, 10U, b, nb, HUD_REF_Y0 + 12U, HUD_PAL0);   /* white */
}

/* ---- the battery notices (srh_hud.h). ---- */
#define HUD_BATT_LOW_Y 20U
void SrhHud_Battery(uint32_t vblank, uint32_t msg)
{
    static const uint8_t low[11] = { G_L, G_O, G_W, G_SPACE, G_B, G_A, G_T, G_T, G_E, G_R, G_Y };
    static const uint8_t off[9]  = { G_P, G_O, G_W, G_E, G_R, G_SPACE, G_O, G_F, G_F };
    static uint32_t s_msg = SRH_BATT_MSG_NONE, s_last = 0U;
    if ((msg == s_msg) && ((msg == SRH_BATT_MSG_NONE) || ((vblank - s_last) < HUD_REFRESH))) return;
    s_msg = msg;
    s_last = vblank;
    refusalLine(HUD_REF_OAM0, 13U, low, (msg != SRH_BATT_MSG_NONE) ? 11U : 0U,
                (msg == SRH_BATT_MSG_OFF) ? HUD_REF_Y0 : HUD_BATT_LOW_Y, HUD_PAL0 + 2U);                       /* red */
    refusalLine(HUD_REF_OAM0 + 13U, 10U, off, (msg == SRH_BATT_MSG_OFF) ? 9U : 0U, HUD_REF_Y0 + 12U, HUD_PAL0); /* white */
}
