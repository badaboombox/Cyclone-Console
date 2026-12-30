/* Game buttons: 12 inputs, debounced, in the DS key layout, plus the Select shortcuts. See srh_btn.c. */
#ifndef SRH_BTN_H
#define SRH_BTN_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* bits 0-9 = the DS KEYINPUT order, 10-11 = X and Y (GBATEK "DS Keypad"); 1 = pressed */
#define SRH_BTN_A      (1U << 0)
#define SRH_BTN_B      (1U << 1)
#define SRH_BTN_SELECT (1U << 2)
#define SRH_BTN_START  (1U << 3)
#define SRH_BTN_RIGHT  (1U << 4)
#define SRH_BTN_LEFT   (1U << 5)
#define SRH_BTN_UP     (1U << 6)
#define SRH_BTN_DOWN   (1U << 7)
#define SRH_BTN_R      (1U << 8)
#define SRH_BTN_L      (1U << 9)
#define SRH_BTN_X      (1U << 10)
#define SRH_BTN_Y      (1U << 11)
#define SRH_BTN_ALL    0xFFFU
#define SRH_BTN_N      12U

void     SrhBtn_Init(void);          /* the 12 pins: inputs with pull-ups */
void     SrhBtn_Tick1ms(void);       /* SysTick */
void     SrhBtn_Poll(void);          /* main loop: carries out the shortcuts (brightness, relight, volume, mute) */
uint32_t SrhBtn_Game(void);          /* the keys the game sees, 1 = pressed */
uint16_t SrhBtn_KeyInput(void);      /* the same as DS registers, 0 = pressed: KEYINPUT 0x4000130 ... */
uint16_t SrhBtn_ExtKeyIn(void);      /* ... and EXTKEYIN 0x4000136 (X, Y; no debug button, pen up, lid open) */

/* the logic without the pins: one 1 ms sample of raw keys (1 = down); called by the tick */
void     SrhBtn_Step(uint32_t raw);

/* Debugger readback */
extern volatile uint32_t g_btn_raw;               /* the pins now */
extern volatile uint32_t g_btn_held;              /* debounced */
extern volatile uint32_t g_btn_game;              /* what the game sees */
extern volatile uint32_t g_btn_count[SRH_BTN_N];  /* presses since boot, by bit */
extern volatile uint32_t g_btn_acts;              /* shortcuts carried out since boot */
extern volatile uint32_t g_btn_inject;            /* write: keys held down as if by hand (tests) */

#ifdef __cplusplus
}
#endif

#endif /* SRH_BTN_H */
