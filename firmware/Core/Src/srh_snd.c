/* DS-style sound unit: 16 channels mixed into the I2S output. Behaviour from GBATEK "DS Sound"
 * (https://problemkaputt.de/gbatek-ds-sound-channels-0-15.htm). Interface and differences: srh_snd.h.
 *
 * Samples live in PSRAM, which the mixer never reads itself: DMA2 Stream 1 copies 64-byte blocks into per-channel caches
 * in SRAM4, one chunk ahead. Every 2 ms, in the I2S DMA interrupt, SrhSnd_Mix
 *   1. mixes chunk k with the parameters latched before it,
 *   2. applies queued events and latches the registers written since,
 *   3. plans chunk k + 1 and queues the blocks it needs.
 * Both interrupts have the same priority, so they share the queue without locks. A block that comes too late plays as
 * silence and is counted in g_snd_underflow.
 *
 * Arithmetic: sample x volume x pan in one exact step, 16 channels summed, master volume, then the DS clip at the 10-bit
 * full scale with the fraction bits kept. After that: optional mono, a 5 Hz DC block, output gain with a 10 ms ramp and
 * a hard peak limit. Pitch is exact (32.32 fixed point); no interpolation unless SRH_SND_OPT_INTERP is set.
 *
 * Kept from the DS: start delays, loops with the ADPCM state of the loop start, HOLD, PSG on channels 8-13, noise on
 * 14-15. Not implemented: capture and the output selectors.
 */
#include "stm32h7xx_hal.h"
#include "srh_snd.h"
#include "srh_audio.h"
#include "srh_sram.h"
#include "srh_sd.h"
#include <stdint.h>

#define CHUNK        SRH_AUD_HALF_FRAMES      /* 64 frames */
#define NSLOT        8U
#define BLK_SH       6U
#define BLK          (1U << BLK_SH)           /* 64-byte sample blocks */
#define NO_TAG       0xFFFFFFFFU
#define ARM7_HZ      16756991ULL              /* 33.513982 MHz / 2 (GBATEK) */
#define NJOB         129U                     /* 16 channels x 8 blocks, + 1 (a full ring holds NJOB - 1) */
#define NEV          128U                     /* test-scenario events */
#define NHC          256U                     /* per-chunk hashes kept */
#define SND_PRIO     8U                       /* = the I2S interrupt (srh_audio.c AUD_IRQ_PRIO) */
#define HPF_A        1072688198LL             /* round(exp(-2 pi 5 / 32000) x 2^30): 5 Hz one-pole high-pass */
#define VOL_DEF      SRH_SND_VOL_DEF
#define RAMP_FRAMES  320U                     /* 10 ms */
#define FNV_BASIS    0x811C9DC5U
#define FNV_PRIME    16777619U

enum { F_PCM8 = 0, F_PCM16 = 1, F_ADPCM = 2, F_PSG = 3, F_NOISE = 4, F_SILENT = 5 };
enum { ST_OFF = 0, ST_PLAY = 1, ST_HOLD = 2 };
enum { EV_CNT = 0, EV_SAD = 1, EV_TMR = 2, EV_PNT = 3, EV_LEN = 4, EV_MASTER = 8, EV_BIAS = 9, EV_VOL = 10,
       EV_OPTS = 11, EV_END = 0xFF };

/* register file as written (the latch copies it into the channels) */
typedef struct
{
  uint32_t cnt, sad, tmr, pnt, len;
  uint32_t seq;                  /* start edges written (bit 31 0 -> 1, or 1 again after the channel ended) */
} snd_sh_t;

typedef struct
{
  /* latched at the start */
  uint32_t sad;                  /* bank offset of the data (ADPCM: of its header word) */
  int32_t  total;                /* samples */
  int32_t  lstart;               /* loop start sample */
  uint32_t fmt, loop, state, seq;
  /* live, latched every chunk */
  uint32_t cnt;
  uint32_t tmr_for;              /* TMR the step was computed for; NO_TAG = recompute */
  int32_t  kl, kr;               /* vol x (128 - pan), vol x pan; 0 when muted */
  uint32_t shift;                /* 6 + divider shift */
  int64_t  pos;                  /* 32.32 source position; negative during the start delay */
  int64_t  step;
  int32_t  last;                 /* last sample produced (HOLD) */
  /* ADPCM */
  int32_t  dec_i;                /* last decoded sample index (-1 = none) */
  int32_t  pcm, prev, idx;       /* value at dec_i, value at dec_i - 1, step index after dec_i */
  int32_t  lp_pcm, lp_idx;
  uint32_t hdr, lp_saved;
  uint32_t rst;                  /* the position wrapped to the loop: restore the loop-start state at the next decode */
  /* PSG / noise */
  int32_t  gen_i;
  uint32_t lfsr;
  int32_t  nz;
  /* sample cache */
  uint32_t tag[NSLOT];
  volatile uint32_t valid;       /* slot bits, set by the fetch interrupt */
  uint32_t cblk;                 /* block cptr points at; NO_TAG = look it up */
  const volatile uint32_t *cptr;
} snd_ch_t;

typedef struct { uint32_t src; uint8_t *dst; uint8_t ch, slot; } snd_job_t;

/* Debugger interface; the event buffers are in SRAM4 (non-cacheable, so a debugger sees them as written) */
volatile uint32_t g_snd_cmd       = 0U;
volatile uint32_t g_snd_err       = 0U;   /* 1 output running, 2 audio not up, 3 test tone playing, 4 bank load failed, 5 PSRAM not up, 6 no song in the bank */
volatile uint32_t g_snd_nev       = 0U;   /* events in g_snd_ev */
volatile uint32_t g_snd_nhash     = 0U;   /* chunks to hash from the scenario start */
volatile uint32_t g_snd_cap_chunk = NO_TAG;   /* chunk whose DS-domain output g_snd_cap keeps */
volatile uint32_t g_snd_runs      = 0U;   /* scenarios armed */
volatile uint32_t g_snd_done      = 0U;   /* chunks hashed so far in this run */
volatile uint32_t g_snd_hash_ds   = 0U;   /* FNV-1a over every hashed (clipped 14.21 L, R) word */
volatile uint32_t g_snd_hash_out  = 0U;   /* FNV-1a over every hashed I2S word */
volatile uint32_t g_snd_chunk     = 0U;   /* chunks mixed since the last arm */
volatile uint32_t g_snd_busy      = 0U;
volatile uint32_t g_snd_vol_def   = VOL_DEF;   /* output gain a scenario starts with while g_snd_vol_fixed = 1 */
volatile uint32_t g_snd_vol_fixed = (SRH_SND_KNOB != 0U) ? 0U : 1U;   /* 0 = the volume knob sets the gain */
volatile uint32_t g_snd_opt_force = 0U;        /* OPT bits on top of the scenario's own (stereo / mono by ear) */
volatile uint32_t g_snd_underflow = 0U, g_snd_fetch_late = 0U, g_snd_jobs = 0U, g_snd_dma_err = 0U,
                  g_snd_fifo_err = 0U, g_snd_ovspd = 0U, g_snd_hang = 0U, g_snd_badaddr = 0U, g_snd_manual = 0U,
                  g_snd_psgch = 0U, g_snd_plan_ovf = 0U, g_snd_qfull = 0U, g_snd_badloop = 0U;
volatile uint32_t g_snd_cyc_max = 0U, g_snd_cyc_last = 0U, g_snd_cyc_avg = 0U;   /* SrhSnd_Mix, CPU cycles per chunk */
volatile uint32_t g_snd_bank_bytes = 0U, g_snd_bank_hash = 0U, g_snd_bank_ok = 0U;   /* ok: 1 loaded, 2 failed */
SRH_SRAM_D3 volatile uint32_t g_snd_ev[NEV * 2U];     /* {chunk | ch << 16 | reg << 24, value} */
SRH_SRAM_D3 volatile uint32_t g_snd_hc[NHC * 2U];     /* per chunk: {ds hash, out hash} */
SRH_SRAM_D3 volatile int32_t  g_snd_cap[CHUNK * 2U];  /* captured chunk: clipped 14.21 L, R per frame */

SRH_SRAM_D3 static uint8_t s_sndring[SRH_SND_CH][NSLOT][BLK];   /* 8 KB sample caches (DMA2 destination) */

static snd_sh_t  s_sh[SRH_SND_CH];
static snd_ch_t  s_ch[SRH_SND_CH];
static uint32_t  s_dirty;
static uint32_t  s_sh_master = 0x807FU, s_sh_bias = 0x200U, s_sh_vol = VOL_DEF, s_sh_opts = 0U;
static uint32_t  s_master = 0x807FU, s_bias = 0x200U, s_vol = VOL_DEF, s_opts = 0U;
static volatile uint32_t s_knob;          /* gain the knob asks for; 0 until its first sample */
static int32_t   s_gain;                  /* output gain now, Q15 */
static int64_t   s_hx[2], s_hy[2];        /* high-pass state L, R */
static int32_t   s_acc[CHUNK * 2U];
static snd_job_t s_job[NJOB];
static uint32_t  s_jh, s_jt, s_jbusy;
static volatile uint32_t s_arm;
static uint32_t  s_k, s_evi, s_nev, s_hn, s_hds, s_hout;   /* s_nev / s_hn: g_snd_nev / g_snd_nhash latched at arm */
static uint32_t  s_cyc_sum, s_cyc_n;
/* where the events come from: g_snd_ev, or a song in the bank. A song is read straight from PSRAM in the mix interrupt:
 * ~400 events a second = ~100 cache lines, and its lines are never a DMA2 source (ES0491 2.8.15 needs the same address) */
static const volatile uint32_t *s_ev = g_snd_ev, *s_song;
static uint32_t  s_song_n;
#ifndef SND_BANK_CPU
#define SND_BANK_CPU ((const volatile uint32_t *)SRH_SND_BANK_BASE)
#endif

/* In .data = DTCM on purpose (192 B): as constants they sit in flash, behind the D-cache the renderer lives in. The
 * section is explicit because GCC moves a never-written static back to .rodata. */
#define SND_DTCM __attribute__((section(".data.srh_snd")))
SND_DTCM static int16_t k_ima_step[89] = {
  7, 8, 9, 10, 11, 12, 13, 14, 16, 17, 19, 21, 23, 25, 28, 31, 34, 37, 41, 45, 50, 55, 60, 66, 73, 80, 88, 97, 107,
  118, 130, 143, 157, 173, 190, 209, 230, 253, 279, 307, 337, 371, 408, 449, 494, 544, 598, 658, 724, 796, 876, 963,
  1060, 1166, 1282, 1411, 1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024, 3327, 3660, 4026, 4428, 4871, 5358, 5894,
  6484, 7132, 7845, 8630, 9493, 10442, 11487, 12635, 13899, 15289, 16818, 18500, 20350, 22385, 24623, 27086, 29794,
  32767 };
SND_DTCM static int8_t k_ima_idx[8] = { -1, -1, -1, -1, 2, 4, 6, 8 };
static const int64_t k_step_max[6] = { 4LL << 32, 2LL << 32, 8LL << 32, 16LL << 32, 16LL << 32, 16LL << 32 };
static const int32_t k_delay[6] = { 3, 3, 11, 1, 1, 0 };

/* ---------------------------------------------------------------------------------------------------- register file */
static inline uint32_t lock(void) { const uint32_t pm = __get_PRIMASK(); __disable_irq(); return pm; }
static inline void unlock(const uint32_t pm) { __set_PRIMASK(pm); }

void SrhSnd_WriteCnt(uint32_t ch, uint32_t v)
{
  if (ch >= SRH_SND_CH) { return; }
  const uint32_t pm = lock();
  snd_sh_t *const r = &s_sh[ch];
  const uint32_t was = ((r->cnt & SRH_SND_CNT_START) != 0U) && ((g_snd_busy & (1U << ch)) != 0U);
  if (((v & SRH_SND_CNT_START) != 0U) && (was == 0U)) { r->seq++; }
  r->cnt = v;
  s_dirty |= 1U << ch;
  unlock(pm);
}
void SrhSnd_WriteSad(uint32_t ch, uint32_t v)
{
  if (ch >= SRH_SND_CH) { return; }
  const uint32_t pm = lock(); s_sh[ch].sad = v & 0x07FFFFFCU; s_dirty |= 1U << ch; unlock(pm);
}
void SrhSnd_WriteTmr(uint32_t ch, uint32_t v)
{
  if (ch >= SRH_SND_CH) { return; }
  const uint32_t pm = lock(); s_sh[ch].tmr = v & 0xFFFFU; s_dirty |= 1U << ch; unlock(pm);
}
void SrhSnd_WritePnt(uint32_t ch, uint32_t v)
{
  if (ch >= SRH_SND_CH) { return; }
  const uint32_t pm = lock(); s_sh[ch].pnt = v & 0xFFFFU; s_dirty |= 1U << ch; unlock(pm);
}
void SrhSnd_WriteLen(uint32_t ch, uint32_t v)
{
  if (ch >= SRH_SND_CH) { return; }
  const uint32_t pm = lock(); s_sh[ch].len = v & 0x3FFFFFU; s_dirty |= 1U << ch; unlock(pm);
}
/* busy = playing now, or a start written that the next latch will take (a DS shows busy at once after a start; a
 * driver polling for the end must not see a just-started channel as ended) */
uint32_t SrhSnd_Busy(void)
{
  const uint32_t pm = lock();
  uint32_t b = g_snd_busy;
  for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++)
  {
    if (((s_sh[ch].cnt & SRH_SND_CNT_START) != 0U) && (s_sh[ch].seq != s_ch[ch].seq)) { b |= 1U << ch; }
    if ((s_sh[ch].cnt & SRH_SND_CNT_START) == 0U) { b &= ~(1U << ch); }   /* a stop written: not busy */
  }
  unlock(pm);
  return b;
}
uint32_t SrhSnd_ReadCnt(uint32_t ch)
{
  if (ch >= SRH_SND_CH) { return 0U; }
  return (s_sh[ch].cnt & ~SRH_SND_CNT_START) | (((SrhSnd_Busy() >> ch) & 1U) << 31);
}
void SrhSnd_WriteSoundCnt(uint32_t v) { s_sh_master = v & 0xBF7FU; }
void SrhSnd_WriteBias(uint32_t v)     { s_sh_bias = v & 0x3FFU; }
void SrhSnd_SetVolume(uint32_t q15)   { s_sh_vol = (q15 > SRH_SND_VOL_MAX) ? SRH_SND_VOL_MAX : q15; }
void SrhSnd_SetKnob(uint32_t q15)     { s_knob = (q15 > SRH_SND_VOL_MAX) ? SRH_SND_VOL_MAX : q15; }
uint32_t SrhSnd_GainIdle(void)        { return ((s_gain == 0) && (s_vol == 0U)) ? 1U : 0U; }
void SrhSnd_SetOpts(uint32_t opts)    { s_sh_opts = opts & 7U; }

/* ------------------------------------------------------------------------------------------------------- latch */
static int64_t step_of(uint32_t tmr)
{
  return (int64_t)((ARM7_HZ << 32) / ((uint64_t)(0x10000U - tmr) * (uint64_t)SRH_AUD_FS));
}

static void ch_start(snd_ch_t *c, const snd_sh_t *r, uint32_t chn)
{
  const uint32_t cnt = r->cnt;
  const uint32_t f = (cnt >> 29) & 3U, rep = (cnt >> 27) & 3U;
  c->state = ST_PLAY;
  c->sad = r->sad;
  c->tmr_for = NO_TAG;
  c->last = 0;
  c->loop = 0U;
  c->total = 0;
  c->lstart = 0;
  if (f == 3U)
  {
    if ((chn >= 8U) && (chn <= 13U))       { c->fmt = F_PSG; }
    else if (chn >= 14U)                   { c->fmt = F_NOISE; }
    else                                   { c->fmt = F_SILENT; g_snd_psgch++; }
  }
  else
  {
    const uint32_t words = r->pnt + r->len;
    if (words < 4U) { c->fmt = F_SILENT; g_snd_hang++; }   /* GBATEK: hangs busy, no sound */
    else if ((r->sad + 4U * words) > SRH_SND_BANK_SIZE) { c->state = ST_OFF; g_snd_badaddr++; return; }
    else
    {
      c->fmt = f;
      if (f == F_PCM8)       { c->total = (int32_t)(4U * words); c->lstart = (int32_t)(4U * r->pnt); }
      else if (f == F_PCM16) { c->total = (int32_t)(2U * words); c->lstart = (int32_t)(2U * r->pnt); }
      else
      {
        c->total  = (int32_t)(8U * (words - 1U));
        c->lstart = (r->pnt >= 1U) ? (int32_t)(8U * (r->pnt - 1U)) : 0;
      }
      if (rep == 1U)
      {
        if (c->total > c->lstart) { c->loop = 1U; }
        else                      { g_snd_badloop++; }
      }
      else if (rep != 2U) { g_snd_manual++; }
    }
  }
  c->pos = -((int64_t)k_delay[c->fmt] << 32);
  c->dec_i = -1; c->pcm = 0; c->prev = 0; c->idx = 0; c->hdr = 0U; c->lp_saved = 0U; c->lp_pcm = 0; c->lp_idx = 0;
  c->rst = 0U;
  c->gen_i = -1; c->lfsr = 0x7FFFU; c->nz = 0;
}

static void latch(void)
{
  s_master = s_sh_master;
  s_bias   = s_sh_bias;
  s_vol    = (g_snd_vol_fixed != 0U) ? s_sh_vol : s_knob;
  s_opts   = s_sh_opts | (g_snd_opt_force & 7U);
  const uint32_t d = s_dirty;
  s_dirty = 0U;
  for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++)
  {
    snd_ch_t *const c = &s_ch[ch];
    const snd_sh_t *const r = &s_sh[ch];
    if ((d & (1U << ch)) != 0U)
    {
      if (r->seq != c->seq)
      {
        c->seq = r->seq;
        if ((r->cnt & SRH_SND_CNT_START) != 0U) { ch_start(c, r, ch); }
      }
      if (((r->cnt & SRH_SND_CNT_START) == 0U) && (c->state != ST_OFF)) { c->state = ST_OFF; }
      c->cnt = r->cnt;
    }
    if ((c->state == ST_HOLD) && ((c->cnt & SRH_SND_CNT_HOLD) == 0U)) { c->state = ST_OFF; }
    if (c->state == ST_OFF) { continue; }
    /* live: volume x pan (127 counts as 128), divider, mute bits, step */
    uint32_t nv = c->cnt & 0x7FU, np = (c->cnt >> 16) & 0x7FU;
    if (nv == 127U) { nv = 128U; }
    if (np == 127U) { np = 128U; }
    static const uint8_t dsh[4] = { 0U, 1U, 2U, 4U };
    c->shift = 6U + dsh[(c->cnt >> 8) & 3U];
    const uint32_t mute = ((ch == 1U) && ((s_master & SRH_SND_MASTER_NOCH1) != 0U)) ||
                          ((ch == 3U) && ((s_master & SRH_SND_MASTER_NOCH3) != 0U));
    c->kl = (mute != 0U) ? 0 : (int32_t)(nv * (128U - np));
    c->kr = (mute != 0U) ? 0 : (int32_t)(nv * np);
    const uint32_t tmr = r->tmr;
    if (tmr != c->tmr_for)
    {
      int64_t st = step_of(tmr);
      if (st > k_step_max[c->fmt]) { st = k_step_max[c->fmt]; g_snd_ovspd++; }
      c->step = st;
      c->tmr_for = tmr;
    }
  }
}

/* ------------------------------------------------------------------------------------------------- sample access */
/* Bank word wi (32-bit index) of a channel, from its SRAM4 cache; bit 32 of the result = present. SRAM4 is slow to
 * reach, so the callers keep the word in a register and read it once.
 */
static __attribute__((noinline)) uint64_t word_in(snd_ch_t *c, uint32_t chn, uint32_t wi)
{
  const uint32_t b = wi >> (BLK_SH - 2U);
  if (b != c->cblk)
  {
    uint32_t s = 0U;
    while ((s < NSLOT) && (c->tag[s] != b)) { s++; }
    if ((s == NSLOT) || ((c->valid & (1U << s)) == 0U)) { g_snd_underflow++; return 0U; }
    c->cblk = b;
    c->cptr = (const volatile uint32_t *)(const void *)&s_sndring[chn][s][0];
  }
  return (1ULL << 32) | c->cptr[wi & ((BLK / 4U) - 1U)];
}

/* The word holding a sample: from the register copy (wt, w), or fetched into it. Reads as 0 while missing. */
#define GET_WORD(dst, wi_)                                                          \
  do {                                                                              \
    const uint32_t wi__ = (wi_);                                                    \
    if (wi__ != wt)                                                                 \
    {                                                                               \
      const uint64_t r__ = word_in(c, chn, wi__);                                   \
      if ((r__ >> 32) != 0U) { wt = wi__; w = (uint32_t)r__; }                      \
      (dst) = (uint32_t)r__;                                                        \
    }                                                                               \
    else { (dst) = w; }                                                             \
  } while (0)

/* ------------------------------------------------------------------------------------------------------------- mix */
/* PCM8 / PCM16. Always inlined with a constant fmt, so each format gets its own loop. */
static inline __attribute__((always_inline))
void mix_smp(snd_ch_t *c, const uint32_t chn, const uint32_t interp, const uint32_t fmt)
{
  int32_t *acc = s_acc;
  int32_t *const end = &s_acc[2U * CHUNK];
  const int32_t kl = c->kl, kr = c->kr, T = c->total, lstart = c->lstart;
  const uint32_t sh = c->shift, loop = c->loop;
  const uint32_t wb = c->sad >> 2;                    /* first data word (SAD is word aligned) */
  const int64_t step = c->step, lr = (int64_t)(T - lstart) << 32;
  int64_t pos = c->pos;
  int32_t last = c->last;
  uint32_t wt = NO_TAG, w = 0U;

  for (; acc != end; acc += 2)
  {
    int32_t s = 0;
    int32_t i = (int32_t)(pos >> 32);
    if (i >= 0)
    {
      if (i >= T)
      {
        if (loop == 0U)
        {
          /* one-shot end: busy clears; HOLD keeps the last sample for the rest of the chunk and after */
          c->state = ((c->cnt & SRH_SND_CNT_HOLD) != 0U) ? ST_HOLD : ST_OFF;
          if (c->state == ST_HOLD)
          {
            const int32_t hl = (last * kl) >> sh, hr = (last * kr) >> sh;
            for (; acc != end; acc += 2) { acc[0] += hl; acc[1] += hr; }
          }
          break;
        }
        while ((int32_t)(pos >> 32) >= T) { pos -= lr; }
        i = (int32_t)(pos >> 32);
      }
      const uint32_t lin = (interp != 0U) && ((i + 1) < T);
      int32_t s1;
      uint32_t v;
      if (fmt == F_PCM8)
      {
        GET_WORD(v, wb + ((uint32_t)i >> 2));
        s = (int32_t)(int8_t)(uint8_t)(v >> (((uint32_t)i & 3U) * 8U)) * 256;
        s1 = s;
        if (lin != 0U)
        {
          const uint32_t j = (uint32_t)i + 1U;
          GET_WORD(v, wb + (j >> 2));
          s1 = (int32_t)(int8_t)(uint8_t)(v >> ((j & 3U) * 8U)) * 256;
        }
      }
      else
      {
        GET_WORD(v, wb + ((uint32_t)i >> 1));
        s = (int32_t)(int16_t)(uint16_t)(v >> (((uint32_t)i & 1U) * 16U));
        s1 = s;
        if (lin != 0U)
        {
          const uint32_t j = (uint32_t)i + 1U;
          GET_WORD(v, wb + (j >> 1));
          s1 = (int32_t)(int16_t)(uint16_t)(v >> ((j & 1U) * 16U));
        }
      }
      if (lin != 0U)
      {
        const int32_t f15 = (int32_t)((uint32_t)pos >> 17);
        s = s + (((s1 - s) * f15) >> 15);
      }
    }
    last = s;
    acc[0] += (s * kl) >> sh;
    acc[1] += (s * kr) >> sh;
    pos += step;
  }
  /* keep the position bounded and canonical (the model does the same) */
  if ((c->state == ST_PLAY) && (loop != 0U) && ((int32_t)(pos >> 32) >= T))
  {
    while ((int32_t)(pos >> 32) >= T) { pos -= lr; }
  }
  c->pos = pos;
  c->last = last;
}

/* ADPCM works in two passes: decode a run of source samples into a buffer, then mix from it (faster than one loop). */

/* Decode samples n0 .. n0 + cnt - 1 into dst; the decoder state (c->pcm, c->idx) is the one after n0 - 1. */
static __attribute__((noinline)) void adpcm_run(snd_ch_t *c, uint32_t chn, int16_t *dst, int32_t n0, int32_t cnt)
{
  const uint32_t wb = (c->sad >> 2) + 1U;             /* first data word: after the header */
  int32_t pcm = c->pcm, idx = c->idx;
  uint32_t n = (uint32_t)n0;
  while (cnt > 0)
  {
    const uint32_t k = n & 7U;
    int32_t m = (int32_t)(8U - k);
    if (m > cnt) { m = cnt; }
    const uint64_t r = word_in(c, chn, wb + (n >> 3));
    if ((r >> 32) == 0U) { g_snd_underflow += (uint32_t)m - 1U; }     /* counted per sample; they decode as nibble 0 */
    uint32_t v = (uint32_t)r >> (4U * k);
    n += (uint32_t)m;
    cnt -= m;
    do
    {
      const int32_t st = k_ima_step[idx];
      int32_t diff = st >> 3;
      if ((v & 1U) != 0U) { diff += st >> 2; }
      if ((v & 2U) != 0U) { diff += st >> 1; }
      if ((v & 4U) != 0U) { diff += st; }
      const int32_t neg = -(int32_t)((v >> 3) & 1U);  /* all ones when the nibble is negative */
      pcm += (diff ^ neg) - neg;
      idx += k_ima_idx[v & 7U];
      if (pcm > 0x7FFF) { pcm = 0x7FFF; }
      if (pcm < (-0x8000 - neg)) { pcm = -0x7FFF; }   /* DS: clamps to -0x7FFF; a header's -0x8000 may stand */
      if (idx < 0) { idx = 0; }
      if (idx > 88) { idx = 88; }
      *dst++ = (int16_t)pcm;
      v >>= 4;
    } while (--m != 0);
  }
  c->pcm = pcm;
  c->idx = idx;
}

#define ADPCM_RUN  (8U * CHUNK + 16U)   /* longest run: 64 frames at step 8.0, + the step before, the 2 kept, the pad */

static void mix_adpcm(snd_ch_t *c, const uint32_t chn, const uint32_t interp)
{
  int16_t buf[ADPCM_RUN];
  int32_t *acc = s_acc;
  const int32_t kl = c->kl, kr = c->kr, T = c->total, lstart = c->lstart;
  const uint32_t sh = c->shift;
  const int64_t step = c->step, tend = (int64_t)T << 32, lr = (int64_t)(T - lstart) << 32;
  int64_t pos = c->pos;
  uint32_t left = CHUNK;

  while ((left != 0U) && (pos < 0)) { pos += step; acc += 2; left--; c->last = 0; }      /* start delay */
  while (left != 0U)
  {
    if (pos >= tend)
    {
      if (c->loop == 0U)
      {
        /* one-shot end: busy clears; HOLD keeps the last sample for the rest of the chunk and after */
        c->state = ((c->cnt & SRH_SND_CNT_HOLD) != 0U) ? ST_HOLD : ST_OFF;
        if (c->state == ST_HOLD)
        {
          const int32_t hl = (c->last * kl) >> sh, hr = (c->last * kr) >> sh;
          for (; left != 0U; left--, acc += 2) { acc[0] += hl; acc[1] += hr; }
        }
        break;
      }
      do { pos -= lr; } while (pos >= tend);
      c->rst = 1U;
    }
    /* frames up to the end of the sample (or of the chunk) */
    uint32_t nf = left;
    if ((pos + (int64_t)(left - 1U) * step) >= tend)
    {
      int64_t p = pos + step;
      for (nf = 1U; p < tend; nf++) { p += step; }
    }
    const int32_t il = (int32_t)((pos + (int64_t)(nf - 1U) * step) >> 32);
    const int32_t target = ((interp != 0U) && ((il + 1) < T)) ? (il + 1) : il;

    if (c->rst != 0U)   /* the loop wrapped: back to the state first seen at the loop start */
    {
      c->rst = 0U;
      c->dec_i = lstart - 1;
      c->pcm = c->lp_pcm;
      c->prev = c->lp_pcm;
      c->idx = c->lp_idx;
    }
    if (c->hdr == 0U)
    {
      const uint64_t h = word_in(c, chn, c->sad >> 2);
      if ((h >> 32) != 0U) { c->pcm = (int16_t)(uint16_t)h; c->idx = (int32_t)(((uint32_t)h >> 16) & 0x7FU); }
      if (c->idx > 88) { c->idx = 88; }
      c->prev = c->pcm;
      c->hdr = 1U;
    }
    /* buf[0], buf[1] = the two samples already decoded (dec_i - 1, dec_i); new ones follow */
    const int32_t b0 = c->dec_i - 1;
    buf[0] = (int16_t)c->prev;
    buf[1] = (int16_t)c->pcm;
    int32_t have = 2;
    int32_t cnt = target - c->dec_i;
    if (cnt > 0)
    {
      int32_t n = c->dec_i + 1;
      if ((c->lp_saved == 0U) && (lstart >= n) && (lstart <= target))   /* the state on entry to the loop start */
      {
        const int32_t a = lstart - n;
        if (a > 0) { adpcm_run(c, chn, &buf[have], n, a); have += a; n += a; cnt -= a; }
        c->lp_pcm = c->pcm; c->lp_idx = c->idx; c->lp_saved = 1U;
      }
      adpcm_run(c, chn, &buf[have], n, cnt);
      have += cnt;
      c->dec_i = target;
      c->prev = buf[have - 2];
    }
    buf[have] = buf[have - 1];     /* at the last sample of the sample the "next" one is itself */

    const int16_t *const bp = buf;
    int32_t s = 0;
    const int64_t org = (int64_t)b0 * (1LL << 32);      /* b0 can be negative: no shift */
    pos -= org;                    /* position inside buf */
    if (interp == 0U)
    {
      for (uint32_t f = nf; f != 0U; f--)
      {
        s = bp[(int32_t)(pos >> 32)];
        acc[0] += (s * kl) >> sh;
        acc[1] += (s * kr) >> sh;
        acc += 2;
        pos += step;
      }
    }
    else
    {
      for (uint32_t f = nf; f != 0U; f--)
      {
        const int16_t *const q = &bp[(int32_t)(pos >> 32)];
        s = q[0];
        s += ((q[1] - s) * (int32_t)((uint32_t)pos >> 17)) >> 15;
        acc[0] += (s * kl) >> sh;
        acc[1] += (s * kr) >> sh;
        acc += 2;
        pos += step;
      }
    }
    pos += org;
    c->last = s;
    left -= nf;
  }
  /* keep the position bounded and canonical (the model does the same) */
  if ((c->state == ST_PLAY) && (c->loop != 0U) && (pos >= tend))
  {
    do { pos -= lr; } while (pos >= tend);
    c->rst = 1U;
  }
  c->pos = pos;
}

/* PSG / noise: no sample data */
static void mix_gen(snd_ch_t *c)
{
  int32_t *acc = s_acc;
  int32_t *const end = &s_acc[2U * CHUNK];
  const int32_t kl = c->kl, kr = c->kr;
  const uint32_t sh = c->shift, psg = (c->fmt == F_PSG) ? 1U : 0U;
  const uint32_t duty = (c->cnt >> 24) & 7U, hi_from = (duty != 7U) ? (7U - duty) : 8U;   /* duty 7: never high */
  const int64_t step = c->step;
  int64_t pos = c->pos;
  int32_t gen = c->gen_i, nz = c->nz, s = 0;
  uint32_t lfsr = c->lfsr;
  for (; acc != end; acc += 2)
  {
    const int32_t i = (int32_t)(pos >> 32);
    if (i < 0) { s = 0; }
    else if (psg != 0U) { s = ((uint32_t)(i & 7) >= hi_from) ? 0x7FFF : -0x7FFF; }
    else
    {
      while (gen < i)
      {
        const uint32_t carry = lfsr & 1U;
        lfsr >>= 1;
        if (carry != 0U) { nz = -0x7FFF; lfsr ^= 0x6000U; } else { nz = 0x7FFF; }
        gen++;
      }
      s = nz;
    }
    acc[0] += (s * kl) >> sh;
    acc[1] += (s * kr) >> sh;
    pos += step;
  }
  /* keep the position bounded and canonical (the model does the same) */
  if (psg != 0U) { if (pos >= 0) { pos -= (int64_t)((pos >> 32) & ~7LL) << 32; } }
  else if (gen > 0) { pos -= (int64_t)gen << 32; gen = 0; }
  c->pos = pos;
  c->last = s;
  c->gen_i = gen; c->nz = nz; c->lfsr = lfsr;
}

static void mix_ch(snd_ch_t *c, uint32_t chn, uint32_t interp)
{
  switch (c->fmt)
  {
    case F_ADPCM: mix_adpcm(c, chn, interp); break;
    case F_PCM16: mix_smp(c, chn, interp, F_PCM16); break;
    case F_PCM8:  mix_smp(c, chn, interp, F_PCM8); break;
    case F_PSG:
    case F_NOISE: mix_gen(c); break;
    default:      c->last = 0; break;   /* F_SILENT: busy, nothing to add */
  }
}

static void mix_hold(const snd_ch_t *c)
{
  const int32_t hl = (c->last * c->kl) >> c->shift, hr = (c->last * c->kr) >> c->shift;
  for (uint32_t f = 0U; f < CHUNK; f++) { s_acc[2U * f] += hl; s_acc[2U * f + 1U] += hr; }
}

/* ------------------------------------------------------------------------------------------------------- fetching */
static void job_kick(void)
{
  if ((s_jbusy != 0U) || (s_jh == s_jt)) { return; }
  const snd_job_t *const j = &s_job[s_jt];
  DMA_Stream_TypeDef *const st = DMA2_Stream1;
  DMA2->LIFCR = DMA_LIFCR_CTCIF1 | DMA_LIFCR_CHTIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CFEIF1;
  st->PAR  = j->src;                       /* memory-to-memory: the "peripheral" port reads PSRAM (srh_psramlat.c) */
  st->M0AR = (uint32_t)j->dst;
  st->NDTR = BLK / 4U;
  st->FCR  = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_0 | DMA_SxFCR_FTH_1;
  st->CR   = DMA_SxCR_DIR_1 | DMA_SxCR_PINC | DMA_SxCR_MINC | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 |
             DMA_SxCR_PBURST_0 | DMA_SxCR_MBURST_0 | DMA_SxCR_PL_0 | DMA_SxCR_TCIE | DMA_SxCR_TEIE;
  st->CR  |= DMA_SxCR_EN;
  s_jbusy = 1U;
}

void SrhSnd_FetchIrq(void)
{
  const uint32_t f = DMA2->LISR & (DMA_LISR_TCIF1 | DMA_LISR_HTIF1 | DMA_LISR_TEIF1 | DMA_LISR_DMEIF1 |
                                   DMA_LISR_FEIF1);
  DMA2->LIFCR = f;     /* clear bits sit at the flag positions */
  if ((f & DMA_LISR_FEIF1) != 0U) { g_snd_fifo_err++; }
  if (s_jbusy == 0U) { return; }
  if ((f & (DMA_LISR_TEIF1 | DMA_LISR_DMEIF1)) != 0U)
  {
    g_snd_dma_err++;
    DMA2_Stream1->CR = 0U;
  }
  else if ((f & DMA_LISR_TCIF1) != 0U)
  {
    const snd_job_t *const j = &s_job[s_jt];
    s_ch[j->ch].valid |= 1U << j->slot;
  }
  else { return; }
  s_jt = (s_jt + 1U) % NJOB;
  s_jbusy = 0U;
  g_snd_jobs++;
  job_kick();
}

static uint32_t s_need[NSLOT + 4U];
static uint32_t s_nneed;

static void need_bytes(uint32_t lo, uint32_t hi)   /* bank offsets, inclusive */
{
  for (uint32_t b = lo >> BLK_SH; b <= (hi >> BLK_SH); b++)
  {
    uint32_t k = 0U;
    while ((k < s_nneed) && (s_need[k] != b)) { k++; }
    if (k < s_nneed) { continue; }
    if (s_nneed >= NSLOT) { g_snd_plan_ovf++; return; }
    s_need[s_nneed++] = b;
  }
}

static void need_samples(const snd_ch_t *c, int32_t a, int32_t b)   /* sample indices, inclusive */
{
  if (a > b) { return; }
  if (c->fmt == F_PCM8)       { need_bytes(c->sad + (uint32_t)a, c->sad + (uint32_t)b); }
  else if (c->fmt == F_PCM16) { need_bytes(c->sad + 2U * (uint32_t)a, c->sad + 2U * (uint32_t)b + 1U); }
  else { need_bytes(c->sad + 4U + ((uint32_t)a >> 1), c->sad + 4U + ((uint32_t)b >> 1)); }
}

static void plan(snd_ch_t *c, uint32_t chn)
{
  s_nneed = 0U;
  if ((c->state == ST_PLAY) && (c->fmt <= F_ADPCM))
  {
    const int32_t T = c->total;
    int32_t ia = (int32_t)(c->pos >> 32);
    if (ia < 0) { ia = 0; }
    const int32_t ib = (int32_t)((c->pos + 63LL * c->step) >> 32) + 1;
    int32_t start = ia;
    if (c->fmt == F_ADPCM)
    {
      if (c->hdr == 0U) { need_bytes(c->sad, c->sad + 3U); start = 0; }
      else if (c->rst != 0U) { start = c->lstart; }
      else { start = c->dec_i + 1; }
    }
    need_samples(c, start, (ib < T) ? ib : (T - 1));
    if ((ib >= T) && (c->loop != 0U))
    {
      const int32_t w = ib - T + 1, lr = T - c->lstart;
      need_samples(c, c->lstart, c->lstart + ((w < lr) ? w : lr) - 1);
    }
  }
  /* keep the slots still needed, refill the rest */
  uint32_t keep = 0U, have = 0U;
  for (uint32_t k = 0U; k < s_nneed; k++)
  {
    for (uint32_t s = 0U; s < NSLOT; s++)
    {
      if (c->tag[s] == s_need[k]) { keep |= 1U << s; have |= 1U << k; break; }
    }
  }
  for (uint32_t s = 0U; s < NSLOT; s++)
  {
    if ((keep & (1U << s)) == 0U) { c->tag[s] = NO_TAG; c->valid &= ~(1U << s); }
  }
  for (uint32_t k = 0U; k < s_nneed; k++)
  {
    if ((have & (1U << k)) != 0U) { continue; }
    uint32_t s = 0U;
    while ((keep & (1U << s)) != 0U) { s++; }      /* s_nneed <= NSLOT: a free slot exists */
    keep |= 1U << s;
    const uint32_t nh = (s_jh + 1U) % NJOB;
    if (nh == s_jt) { g_snd_qfull++; continue; }
    c->tag[s] = s_need[k];
    s_job[s_jh].src  = SRH_SND_BANK_BASE + (s_need[k] << BLK_SH);
    s_job[s_jh].dst  = &s_sndring[chn][s][0];
    s_job[s_jh].ch   = (uint8_t)chn;
    s_job[s_jh].slot = (uint8_t)s;
    s_jh = nh;
  }
  c->cblk = NO_TAG;
}

/* ------------------------------------------------------------------------------------------------- reset, events */
static void snd_reset(void)
{
  for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++)
  {
    snd_ch_t *const c = &s_ch[ch];
    s_sh[ch].cnt = 0U; s_sh[ch].sad = 0U; s_sh[ch].tmr = 0U; s_sh[ch].pnt = 0U; s_sh[ch].len = 0U; s_sh[ch].seq = 0U;
    c->state = ST_OFF; c->seq = 0U; c->cnt = 0U; c->tmr_for = NO_TAG; c->last = 0;
    for (uint32_t s = 0U; s < NSLOT; s++) { c->tag[s] = NO_TAG; }
    c->valid = 0U;
    c->cblk = NO_TAG;
  }
  s_dirty = 0U;
  s_sh_master = 0x807FU; s_sh_bias = 0x200U; s_sh_opts = 0U;
  s_sh_vol = (g_snd_vol_def > SRH_SND_VOL_MAX) ? SRH_SND_VOL_MAX : g_snd_vol_def;
  s_master = s_sh_master; s_bias = s_sh_bias; s_opts = s_sh_opts;
  s_vol = (g_snd_vol_fixed != 0U) ? s_sh_vol : s_knob;
  s_gain = 0;
  s_hx[0] = s_hx[1] = 0; s_hy[0] = s_hy[1] = 0;
  g_snd_busy = 0U;
}

static void apply_events(uint32_t k)
{
  const uint32_t n = s_nev;
  while (s_evi < n)
  {
    const uint32_t w = s_ev[2U * s_evi], v = s_ev[2U * s_evi + 1U];
    if ((w & 0xFFFFU) > k) { break; }        /* sorted by chunk; one dated earlier is applied now */
    const uint32_t ch = (w >> 16) & 0xFU, reg = w >> 24;
    switch (reg)
    {
      case EV_CNT:    SrhSnd_WriteCnt(ch, v); break;
      case EV_SAD:    SrhSnd_WriteSad(ch, v); break;
      case EV_TMR:    SrhSnd_WriteTmr(ch, v); break;
      case EV_PNT:    SrhSnd_WritePnt(ch, v); break;
      case EV_LEN:    SrhSnd_WriteLen(ch, v); break;
      case EV_MASTER: SrhSnd_WriteSoundCnt(v); break;
      case EV_BIAS:   SrhSnd_WriteBias(v); break;
      case EV_VOL:    SrhSnd_SetVolume(v); break;
      case EV_OPTS:   SrhSnd_SetOpts(v); break;
      default: break;
    }
    s_evi++;
  }
}

static inline uint32_t fnv(uint32_t h, uint32_t w) { return (h ^ w) * FNV_PRIME; }

/* ------------------------------------------------------------------------------------------------------ the chunk */
/* one side of the output stage: DC block, gain, peak limit (x = clipped 14.21) */
static inline __attribute__((always_inline))
int32_t out_side(const int64_t x, int64_t *hx, int64_t *hy, const int32_t gain, const uint32_t hpf)
{
  const int64_t y = (hpf != 0U) ? (x - *hx + ((HPF_A * *hy) >> 30)) : x;
  *hx = x;
  *hy = y;
  int64_t v = ((y * (int64_t)gain) + (1LL << 29)) >> 30;
  const int64_t pk = (int64_t)SRH_SND_PEAK_MAX;
  if (v > pk) { v = pk; } else if (v < -pk) { v = -pk; }
  return (int32_t)v;
}

uint32_t SrhSnd_Mix(uint32_t *dst, uint32_t stop)
{
  const uint32_t t0 = DWT->CYCCNT;
  if ((s_arm != 0U) && (s_jbusy == 0U) && (s_jh == s_jt))
  {
    snd_reset();
    const uint32_t song = (s_arm == 2U) ? 1U : 0U;
    s_arm = 0U;
    s_k = 0U;
    s_evi = 0U;
    s_ev = (song != 0U) ? s_song : g_snd_ev;
    s_nev = (song != 0U) ? s_song_n : ((g_snd_nev < NEV) ? g_snd_nev : NEV);
    s_hn = (g_snd_nhash < 0x10000U) ? g_snd_nhash : 0x10000U;
    s_hds = FNV_BASIS;
    s_hout = FNV_BASIS;
    g_snd_done = 0U;
    g_snd_runs++;
  }
  const uint32_t k = s_k;
  const uint32_t silent = ((stop != 0U) && (s_gain == 0)) ? 1U : 0U;

  for (uint32_t i = 0U; i < (2U * CHUNK); i++) { s_acc[i] = 0; }
  const uint32_t interp = s_opts & SRH_SND_OPT_INTERP;
  for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++)
  {
    snd_ch_t *const c = &s_ch[ch];
    if (c->state == ST_PLAY)      { mix_ch(c, ch, interp); }
    else if (c->state == ST_HOLD) { mix_hold(c); }
  }

  /* master, clip (DS window, fraction kept), mono, DC block, gain, 16-bit */
  int32_t mv = (int32_t)(s_master & 0x7FU);
  if (mv == 127) { mv = 128; }
  if ((s_master & SRH_SND_MASTER_EN) == 0U) { mv = 0; }
  const int64_t lo = -((int64_t)s_bias << 21), hi = ((int64_t)(1024U - s_bias) << 21) - 1;
  const uint32_t mono = s_opts & SRH_SND_OPT_MONO, hpf = ((s_opts & SRH_SND_OPT_NOHPF) == 0U) ? 1U : 0U;
  const int32_t tgt = (stop != 0U) ? 0 : (int32_t)s_vol;
  int32_t rstep = (int32_t)(s_vol / RAMP_FRAMES);
  if (rstep < 1) { rstep = 1; }
  const uint32_t hashing = (k < s_hn) ? 1U : 0U;
  uint32_t hds = FNV_BASIS, hout = FNV_BASIS;
  const uint32_t cap = (k == g_snd_cap_chunk) ? 1U : 0U;
  int32_t gain = s_gain;
  int64_t hxl = s_hx[0], hxr = s_hx[1], hyl = s_hy[0], hyr = s_hy[1];
  for (uint32_t f = 0U; f < CHUNK; f++)
  {
    int64_t xl = (int64_t)s_acc[2U * f] * mv, xr = (int64_t)s_acc[2U * f + 1U] * mv;
    if (xl < lo) { xl = lo; } else if (xl > hi) { xl = hi; }
    if (xr < lo) { xr = lo; } else if (xr > hi) { xr = hi; }
    if (hashing != 0U)
    {
      hds = fnv(fnv(hds, (uint32_t)(int32_t)xl), (uint32_t)(int32_t)xr);
      s_hds = fnv(fnv(s_hds, (uint32_t)(int32_t)xl), (uint32_t)(int32_t)xr);
    }
    if (cap != 0U) { g_snd_cap[2U * f] = (int32_t)xl; g_snd_cap[2U * f + 1U] = (int32_t)xr; }
    if (mono != 0U) { xl = (xl + xr) >> 1; xr = xl; }
    if (gain < tgt)      { gain += rstep; if (gain > tgt) { gain = tgt; } }
    else if (gain > tgt) { gain -= rstep; if (gain < tgt) { gain = tgt; } }
    const int32_t o0 = out_side(xl, &hxl, &hyl, gain, hpf);
    const int32_t o1 = out_side(xr, &hxr, &hyr, gain, hpf);
    const uint32_t word = (uint32_t)(uint16_t)(int16_t)o0 | ((uint32_t)(uint16_t)(int16_t)o1 << 16);
    dst[f] = word;
    if (hashing != 0U) { hout = fnv(hout, word); s_hout = fnv(s_hout, word); }
  }
  s_gain = gain;
  s_hx[0] = hxl; s_hx[1] = hxr; s_hy[0] = hyl; s_hy[1] = hyr;
  if (hashing != 0U)
  {
    if (k < NHC) { g_snd_hc[2U * k] = hds; g_snd_hc[2U * k + 1U] = hout; }
    g_snd_hash_ds = s_hds;
    g_snd_hash_out = s_hout;
    g_snd_done = k + 1U;
  }

  /* chunk k done: events, latch, plan k + 1 */
  apply_events(k);
  latch();
  if ((s_jbusy != 0U) || (s_jh != s_jt)) { g_snd_fetch_late++; }
  else
  {
    for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++) { plan(&s_ch[ch], ch); }
    job_kick();
  }
  uint32_t busy = 0U;
  for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++) { if (s_ch[ch].state == ST_PLAY) { busy |= 1U << ch; } }
  g_snd_busy = busy;
  s_k = k + 1U;
  g_snd_chunk = s_k;

  const uint32_t cyc = DWT->CYCCNT - t0;
  g_snd_cyc_last = cyc;
  if (cyc > g_snd_cyc_max) { g_snd_cyc_max = cyc; }
  s_cyc_sum += cyc;
  if (++s_cyc_n == 512U) { g_snd_cyc_avg = s_cyc_sum / 512U; s_cyc_sum = 0U; s_cyc_n = 0U; }
  return silent;
}

/* ------------------------------------------------------------------------------------------------- init, SWD poll */
void SrhSnd_Init(void)
{
  __HAL_RCC_DMA2_CLK_ENABLE();
  DMA2_Stream1->CR = 0U;
  DMAMUX1_Channel9->CCR = 0U;          /* DMA2 Stream 1 = DMAMUX1 channel 9; request 0 = none (memory-to-memory) */
  snd_reset();
  HAL_NVIC_SetPriority(DMA2_Stream1_IRQn, SND_PRIO, 0U);
  HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
}

void SrhSnd_FaultStop(void)
{
  if ((RCC->AHB1ENR & RCC_AHB1ENR_DMA2EN) == 0U) { return; }
  DMA2_Stream1->CR = 0U;
}

/* The bank's song, an event list (header word 3 = its offset). 1 = s_song / s_song_n are set. */
static uint32_t song_find(void)
{
  if ((g_snd_bank_ok != 1U) || (g_snd_bank_bytes > SRH_SND_BANK_SIZE)) { return 0U; }
  const uint32_t off = SND_BANK_CPU[3];
  if ((off == 0U) || ((off & 7U) != 0U) || (off >= g_snd_bank_bytes) || ((g_snd_bank_bytes - off) < 8U)) { return 0U; }
  const uint32_t n = SND_BANK_CPU[off / 4U];
  if (n > ((g_snd_bank_bytes - off - 8U) / 8U)) { return 0U; }
  s_song = &SND_BANK_CPU[(off / 4U) + 2U];
  s_song_n = n;
  return 1U;
}

void SrhSnd_Poll(void)
{
  const uint32_t cmd = g_snd_cmd;
  if (cmd == 0U) { return; }
  g_snd_cmd = 0U;
  if ((cmd == 1U) || (cmd == 5U))
  {
    if (g_aud_init != 1U) { g_snd_err = 2U; return; }
    if ((g_aud_state != 0U) && (g_aud_src != SRH_AUD_SRC_SND)) { g_snd_err = 3U; return; }
    if ((cmd == 5U) && ((s_arm != 0U) || (song_find() == 0U))) { g_snd_err = 6U; return; }
    g_snd_err = 0U;
    s_arm = (cmd == 5U) ? 2U : 1U;
    if (g_aud_state == 0U) { SrhAudio_Start(SRH_AUD_SRC_SND); }
    else if (g_aud_state == 2U) { SrhAudio_Start(SRH_AUD_SRC_SND); }   /* resume during a fade-out */
  }
  else if (cmd == 2U) { SrhAudio_RequestStop(); }
  else if (cmd == 3U)
  {
    extern volatile int g_psram_mm_ok;
    if (g_aud_state != 0U) { g_snd_err = 1U; return; }
    if (g_psram_mm_ok != 1) { g_snd_err = 5U; g_snd_bank_ok = 2U; return; }
    g_snd_bank_ok = 0U;
    uint32_t n = 0U, h = 0U;
    if (SrhSd_LoadFileTo("SNDBANK.BIN", (void *)SRH_SND_BANK_BASE, SRH_SND_BANK_SIZE, &n, &h) != 0)
    {
      g_snd_bank_bytes = n; g_snd_bank_hash = h; g_snd_bank_ok = 1U; g_snd_err = 0U;
    }
    else { g_snd_bank_ok = 2U; g_snd_err = 4U; }
  }
  else if (cmd == 4U)
  {
    for (uint32_t ch = 0U; ch < SRH_SND_CH; ch++) { SrhSnd_WriteCnt(ch, 0U); }
  }
}
