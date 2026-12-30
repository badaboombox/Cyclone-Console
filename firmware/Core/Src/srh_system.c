/* Cyclone Console - cycle counter, heap, abort() and the stack check. */
#include "stm32h7xx_hal.h"
#include "srh_system.h"
#include <stddef.h>

void SrhSystem_StartCycleCounter(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* The heap is an array in AXI SRAM. The driver makes many small allocations at start-up, ~26 KB in all.
 * newlib's own _sbrk would hang when the heap is full; this one returns the failure and counts it. */
#ifndef HEAP_BYTES
#define HEAP_BYTES (32U * 1024U)
#endif

static uint8_t g_heap[HEAP_BYTES] __attribute__((section(".rixheap")));
volatile uint32_t g_sbrk_used = 0;
volatile uint32_t g_sbrk_fail = 0;

void *_sbrk(ptrdiff_t incr)
{
  if (incr < 0) return (void *)-1;
  if ((g_sbrk_used + (uint32_t)incr) > HEAP_BYTES)
  {
    g_sbrk_fail++;
    return (void *)-1;
  }
  uint8_t *p = &g_heap[g_sbrk_used];
  g_sbrk_used += (uint32_t)incr;
  return p;
}

/* Keeps the caller's address, so a debugger can tell which check failed. */
volatile uint32_t g_abort_from = 0;

void abort(void)
{
  g_abort_from = (uint32_t)(uintptr_t)__builtin_return_address(0);
  for (;;) { }
}

/* The MPU guard below the stack (srh_mpu.c) stops an ordinary overflow. A large frame can step over its 32 bytes, so
 * this looks for damage below it: the startup code filled that memory with STACK_FILL, and nothing else uses it. */
#define STACK_FILL 0xA5A5A5A5U
volatile uint32_t g_stack_overrun = 0;

void SrhSystem_CheckStack(void)
{
  extern uint32_t _end[], _stack_guard[];
  if (g_stack_overrun != 0U) { return; }
  for (const volatile uint32_t *p = (const volatile uint32_t *)(((uint32_t)_end + 3U) & ~3U);
       p < (const volatile uint32_t *)_stack_guard; p++)
  {
    if (*p != STACK_FILL) { g_stack_overrun = (uint32_t)p; return; }
  }
}
