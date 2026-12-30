/**
  ******************************************************************************
  * @file    Templates/Src/stm32h7xx_it.c
  * @author  MCD Application Team
  * @brief   Main Interrupt Service Routines for Cortex-M7.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* Changed for the Cyclone Console: fault capture and the interrupts this board uses. */

#include "main.h"
#include "stm32h7xx_it.h"
#include "srh_audio.h"
#include "srh_btn.h"
#include "srh_power.h"
#include "srh_snd.h"
#include "srh_wdg.h"

void NMI_Handler(void)
{
}

/* Any fault ends here: the sound stops, the registers are saved, and the CPU parks so that a debugger can read them.
 *   g_hf[0]  0x48464C54 ("HFLT") once filled      [1] faults taken
 *   [2..9]   stacked R0 R1 R2 R3 R12 LR PC xPSR
 *   [10] CFSR [11] HFSR [12] BFAR [13] MMFAR [14] ICSR [15] SHCSR
 *   [16] EXC_RETURN [17] MSP at entry [18] PSP
 *   [19..26] R4..R11 */
volatile uint32_t g_hf[27];

void SrhHardFault_Capture(uint32_t *frame, uint32_t exc_return, uint32_t *r4_11)
  __attribute__((used, noreturn));
void SrhHardFault_Capture(uint32_t *frame, uint32_t exc_return, uint32_t *r4_11)
{
  SrhAudio_FaultStop();
  g_hf[1] = g_hf[1] + 1U;
  if (g_hf[0] != 0x48464C54U)          /* keep the first fault */
  {
    for (uint32_t i = 0; i < 8U; i++) { g_hf[2U + i] = frame[i]; }
    g_hf[10] = SCB->CFSR;
    g_hf[11] = SCB->HFSR;
    g_hf[12] = SCB->BFAR;
    g_hf[13] = SCB->MMFAR;
    g_hf[14] = SCB->ICSR;
    g_hf[15] = SCB->SHCSR;
    g_hf[16] = exc_return;
    g_hf[17] = (uint32_t)frame;
    g_hf[18] = __get_PSP();
    for (uint32_t i = 0; i < 8U; i++) { g_hf[19U + i] = r4_11[i]; }
    g_hf[0] = 0x48464C54U;
  }
  for (;;) { SrhWdg_Park(); }          /* a watchdog reset would clear g_hf */
}

/* STM32CubeProgrammer sometimes reads 4 bytes at 0x0000FFFF when it connects. That runs past the end of ITCM, and the
 * CPU takes the fault for it. Exactly this fault is cleared and the program goes on. If the same instruction faults
 * again within 1 ms, it is a real one.
 *   g_mm_recover: [0] recoveries [1] last PC [2] cycle count then [3] EXC_RETURN */
volatile uint32_t g_mm_recover[4];

uint32_t SrhFault_TryRecover(const uint32_t *frame, uint32_t exc_return)
  __attribute__((used));
uint32_t SrhFault_TryRecover(const uint32_t *frame, uint32_t exc_return)
{
  const uint32_t cfsr   = SCB->CFSR;
  const uint32_t hfsr   = SCB->HFSR;
  const uint32_t active = SCB->ICSR & SCB_ICSR_VECTACTIVE_Msk;
  const uint32_t now    = DWT->CYCCNT;
  const uint32_t pc     = frame[6];
  if ((cfsr != 0x82U) || (SCB->MMFAR != 0x00010000U)) { return 0U; }
  if (!(((active == 4U) && (hfsr == 0U)) ||                    /* MemManage */
        ((active == 3U) && (hfsr == SCB_HFSR_FORCED_Msk))))    /* escalated to HardFault */
  {
    return 0U;
  }
  if ((g_mm_recover[0] != 0U) && (pc == g_mm_recover[1]) &&
      ((now - g_mm_recover[2]) < 550000U))                     /* 1 ms */
  {
    return 0U;
  }
  SCB->CFSR = cfsr;
  if (hfsr != 0U) { SCB->HFSR = hfsr; }
  g_mm_recover[0] = g_mm_recover[0] + 1U;
  g_mm_recover[1] = pc;
  g_mm_recover[2] = now;
  g_mm_recover[3] = exc_return;
  return 1U;
}

/* Naked: R4-R11 and the stack must be saved before anything touches them. */
void HardFault_Handler(void) __attribute__((naked));
void HardFault_Handler(void)
{
  __asm volatile(
    "tst   lr, #4                 \n"
    "ite   eq                     \n"
    "mrseq r0, msp                \n"
    "mrsne r0, psp                \n"
    "mov   r1, lr                 \n"
    "push  {r4-r11}               \n"
    "push  {r0, lr}               \n"
    "bl    SrhFault_TryRecover    \n"
    "cmp   r0, #0                 \n"
    "pop   {r0, lr}               \n"
    "beq   1f                     \n"
    "pop   {r4-r11}               \n"
    "bx    lr                     \n"
    "1:                           \n"
    "mov   r1, lr                 \n"
    "mov   r2, sp                 \n"
    "b     SrhHardFault_Capture   \n");
}

void MemManage_Handler(void) __attribute__((alias("HardFault_Handler")));
void BusFault_Handler(void) __attribute__((alias("HardFault_Handler")));
void UsageFault_Handler(void) __attribute__((alias("HardFault_Handler")));

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
  HAL_IncTick();
  SrhPower_Tick1ms();
  SrhBtn_Tick1ms();
  SrhWdg_Tick1ms();
}

/* vblank from the FPGA, PA0 */
void EXTI0_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_0);
}

/* power button from the LTC2954, PA1 */
void EXTI1_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_1);
}

/* sound output to I2S2 */
void DMA1_Stream0_IRQHandler(void)
{
  SrhAudio_DmaIrq();
}

/* sound samples from PSRAM */
void DMA2_Stream1_IRQHandler(void)
{
  SrhSnd_FetchIrq();
}

/* 3D command stream (srh_fmc.c) */
void MDMA_IRQHandler(void)
{
  extern MDMA_HandleTypeDef hmdma_bc;
  HAL_MDMA_IRQHandler(&hmdma_bc);
}
