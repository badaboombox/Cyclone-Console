/* Boot check of SRAM1/2 and SRAM4. It runs after the MPU setup, tests only the bytes no buffer uses, and leaves them
 * zero.
 */
#include "srh_sram.h"
#include "stm32h7xx.h"

volatile uint32_t g_sram_ok      = 0U;
volatile uint32_t g_sram_errs    = 0U;
volatile uint32_t g_sram_first   = 0U;
volatile uint32_t g_sram_ecc     = 0U;
volatile uint32_t g_sram_ecc_far = 0U;
volatile uint32_t g_sram_rcc     = 0U;
volatile uint32_t g_sram_d2_free = 0U;
volatile uint32_t g_sram_d3_free = 0U;

/* linker script: end of what the sections allocated, end of each region */
extern uint8_t _esramd2[], _sram_d2_end[], _esramd3[], _sram_d3_end[];

static void bad(uint32_t a)
{
    if (g_sram_errs == 0U) g_sram_first = a;
    g_sram_errs = g_sram_errs + 1U;
}

static void test_region(uint32_t start, uint32_t end)
{
    /* every bit both ways, address-dependent so an aliased or stuck address line shows */
    for (uint32_t pass = 0U; pass < 2U; pass++)
    {
        const uint32_t x = (pass == 0U) ? 0xA5A5A5A5U : 0x5A5A5A5AU;
        for (uint32_t a = start; a < end; a += 4U) *(volatile uint32_t *)a = a ^ x;
        for (uint32_t a = start; a < end; a += 4U)
        {
            if (*(volatile uint32_t *)a != (a ^ x)) bad(a);
        }
    }
    /* partial-word writes into the first and last word: each is a read-modify-write that checks the word's ECC
     * (RM0468 §3.2) -- valid now, since every word was written whole; must change only its own bytes */
    if (end >= start + 8U)
    {
        const uint32_t ends[2] = { start, end - 4U };
        for (uint32_t i = 0U; i < 2U; i++)
        {
            const uint32_t a = ends[i];
            *(volatile uint32_t *)a = 0x11223344U;
            *(volatile uint8_t *)a = 0xABU;
            *(volatile uint16_t *)(a + 2U) = 0xCDEFU;
            if (*(volatile uint32_t *)a != 0xCDEF33ABU) bad(a);
        }
    }
    for (uint32_t a = start; a < end; a += 4U) *(volatile uint32_t *)a = 0U;
}

static uint32_t ecc_flags(RAMECC_MonitorTypeDef *m)
{
    return m->SR & (RAMECC_SR_SEDCF | RAMECC_SR_DEDF | RAMECC_SR_DEBWDF);
}

void SrhSram_Verify(void)
{
    /* latch the failing address of any ECC error from here on (flags are set either way) */
    RAMECC2_Monitor1->CR |= RAMECC_CR_ECCELEN;   /* SRAM1 */
    RAMECC2_Monitor2->CR |= RAMECC_CR_ECCELEN;   /* SRAM2 */
    RAMECC3_Monitor1->CR |= RAMECC_CR_ECCELEN;   /* SRAM4 */

    g_sram_rcc = RCC->AHB2ENR;
    const uint32_t clocks = RCC_AHB2ENR_SRAM1EN | RCC_AHB2ENR_SRAM2EN;

    const uint32_t d2 = ((uint32_t)_esramd2 + 3U) & ~3U, d2e = (uint32_t)_sram_d2_end;
    const uint32_t d3 = ((uint32_t)_esramd3 + 3U) & ~3U, d3e = (uint32_t)_sram_d3_end;
    g_sram_d2_free = (d2e > d2) ? (d2e - d2) : 0U;
    g_sram_d3_free = (d3e > d3) ? (d3e - d3) : 0U;

    uint32_t fail = 0U;
    if ((g_sram_rcc & clocks) != clocks)
    {
        fail |= 0x10U;   /* do not touch SRAM1/2 with their clocks off */
    }
    else if (g_sram_d2_free != 0U)
    {
        test_region(d2, d2e);
    }
    if (g_sram_d3_free != 0U) test_region(d3, d3e);
    if (g_sram_errs != 0U) fail |= 0x20U;

    /* flags since reset, from the startup zero-fill onwards; none expected (whole-word writes never check) */
    g_sram_ecc = ecc_flags(RAMECC2_Monitor1) | (ecc_flags(RAMECC2_Monitor2) << 8) | (ecc_flags(RAMECC3_Monitor1) << 16);
    if (g_sram_ecc != 0U)
    {
        fail |= 0x40U;
        g_sram_ecc_far = (RAMECC2_Monitor1->FAR != 0U) ? RAMECC2_Monitor1->FAR
                       : ((RAMECC2_Monitor2->FAR != 0U) ? RAMECC2_Monitor2->FAR : RAMECC3_Monitor1->FAR);
    }
    g_sram_ok = (fail == 0U) ? 1U : fail;
}
