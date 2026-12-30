/* DS-style sound unit: 16 channels mixed into the I2S output. See srh_snd.c.
 *
 * The interface is the DS's own sound registers, as documented in GBATEK "DS Sound"
 * (https://problemkaputt.de/gbatek-ds-sound-channels-0-15.htm). Differences:
 *  - SAD is a byte offset into the PSRAM sound bank, not a DS address.
 *  - Register writes take effect at the next 2 ms chunk boundary.
 *  - SAD, PNT, LEN, format and repeat are latched at the start; volume, pan, duty, hold and timer stay live.
 *  - No sound capture.
 */
#ifndef SRH_SND_H
#define SRH_SND_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SRH_SND_CH          16U
#define SRH_SND_BANK_BASE   0x90400000U   /* PSRAM 0x400000-0x67FFFF */
#define SRH_SND_BANK_SIZE   0x00280000U   /* 2.5 MB */

/* SOUNDxCNT (GBATEK "DS Sound Channels 0..15") */
#define SRH_SND_CNT_VOL(v)    ((uint32_t)(v) & 0x7FU)          /* 0..127 */
#define SRH_SND_CNT_DIV(d)    (((uint32_t)(d) & 3U) << 8)      /* 0 /1, 1 /2, 2 /4, 3 /16 */
#define SRH_SND_CNT_HOLD      (1U << 15)
#define SRH_SND_CNT_PAN(p)    (((uint32_t)(p) & 0x7FU) << 16)  /* 0 left .. 64 centre .. 127 right */
#define SRH_SND_CNT_DUTY(d)   (((uint32_t)(d) & 7U) << 24)     /* PSG */
#define SRH_SND_CNT_REP(r)    (((uint32_t)(r) & 3U) << 27)     /* 0 manual, 1 loop, 2 one-shot */
#define SRH_SND_CNT_FMT(f)    (((uint32_t)(f) & 3U) << 29)     /* 0 PCM8, 1 PCM16, 2 IMA-ADPCM, 3 PSG / noise */
#define SRH_SND_CNT_START     (1U << 31)
/* SOUNDCNT */
#define SRH_SND_MASTER_VOL(v) ((uint32_t)(v) & 0x7FU)
#define SRH_SND_MASTER_NOCH1  (1U << 12)   /* channel 1 not to the mixer */
#define SRH_SND_MASTER_NOCH3  (1U << 13)
#define SRH_SND_MASTER_EN     (1U << 15)

void     SrhSnd_Init(void);                   /* once at boot, after SrhAudio_Init */
void     SrhSnd_Poll(void);                   /* main loop: SWD commands (bank load, test scenarios) */
uint32_t SrhSnd_Mix(uint32_t *dst, uint32_t stop);   /* one 64-frame chunk; stop = fade to silence; returns 1 if the chunk was all silent */
void     SrhSnd_FetchIrq(void);               /* DMA2 Stream 1: PSRAM -> SRAM4 sample block fetches */
void     SrhSnd_FaultStop(void);              /* fault path: DMA2 Stream 1 off */

/* The register file. ch 0..15. Callable from the main loop (or from code at the mixer's own priority). */
void     SrhSnd_WriteCnt(uint32_t ch, uint32_t v);   /* bit 31 0 -> 1 starts (also after a one-shot ended), 1 -> 0 stops */
void     SrhSnd_WriteSad(uint32_t ch, uint32_t v);   /* byte offset into the bank region, word aligned */
void     SrhSnd_WriteTmr(uint32_t ch, uint32_t v);   /* rate = 16,756,991 Hz / (0x10000 - TMR) */
void     SrhSnd_WritePnt(uint32_t ch, uint32_t v);   /* loop start, words */
void     SrhSnd_WriteLen(uint32_t ch, uint32_t v);   /* loop / remaining length, words (22 bits) */
uint32_t SrhSnd_ReadCnt(uint32_t ch);                /* the last CNT written, bit 31 = busy now */
void     SrhSnd_WriteSoundCnt(uint32_t v);           /* SOUNDCNT; boot value 0x807F (enabled, master 127) */
void     SrhSnd_WriteBias(uint32_t v);               /* SOUNDBIAS 0..0x3FF (default 0x200): sets the clip window */
uint32_t SrhSnd_Busy(void);                          /* bit n = channel n busy */

/* Output stage (not DS registers) */
#define SRH_SND_VOL_MAX  1843U   /* -25 dB, Q15 of full scale: the loudest setting */
#define SRH_SND_VOL_DEF  1163U   /* -29 dB at power-on */
#define SRH_SND_KNOB     0U      /* 0 = the Select shortcuts set the volume; 1 = the knob does (see srh_vol.c) */
#define SRH_SND_PEAK_MAX 3686U   /* -19 dBFS: hard limit on every output sample */
void     SrhSnd_SetKnob(uint32_t q15);               /* output gain from the volume knob (srh_vol.c), clamped to
                                                        SRH_SND_VOL_MAX, 10 ms ramp */
void     SrhSnd_SetVolume(uint32_t q15);             /* the gain used instead while g_snd_vol_fixed = 1 */
uint32_t SrhSnd_GainIdle(void);                      /* 1 = gain is 0 and stays 0: every output word is 0 */
#define SRH_SND_OPT_INTERP  (1U << 0)   /* linear interpolation of PCM / ADPCM (default off = DS sample hold) */
#define SRH_SND_OPT_MONO    (1U << 1)   /* (L + R) / 2 to both speakers */
#define SRH_SND_OPT_NOHPF   (1U << 2)   /* turn the 5 Hz DC block off */
void     SrhSnd_SetOpts(uint32_t opts);

/* Debugger, g_snd_cmd: 1 = play the events in g_snd_ev, 2 = fade out and stop, 3 = load SNDBANK.BIN from the SD card,
 * 4 = stop all channels, 5 = play the bank's song. g_snd_err says why a command was refused.
 */
extern volatile uint32_t g_snd_cmd;
extern volatile uint32_t g_snd_vol_def;     /* the output gain while g_snd_vol_fixed = 1 (buttons: srh_vol.c) */
extern volatile uint32_t g_snd_vol_fixed;   /* 1 = ignore the knob, play at g_snd_vol_def; boot: SRH_SND_KNOB */
extern volatile uint32_t g_snd_opt_force;   /* SRH_SND_OPT_* bits switched on on top of SrhSnd_SetOpts, live */

#ifdef __cplusplus
}
#endif

#endif /* SRH_SND_H */
