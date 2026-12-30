/* Cyclone Console - cycle counter and stack check; the heap and abort() live in srh_system.c too. */
#ifndef SRH_SYSTEM_H
#define SRH_SYSTEM_H

#include <stdint.h>

void SrhSystem_StartCycleCounter(void);
void SrhSystem_CheckStack(void);          /* main loop */

extern volatile uint32_t g_stack_overrun; /* first word found overwritten below the stack guard, 0 = none */
extern volatile uint32_t g_sbrk_used;     /* heap bytes handed out */
extern volatile uint32_t g_sbrk_fail;
extern volatile uint32_t g_abort_from;    /* return address of the abort() call */

#endif /* SRH_SYSTEM_H */
