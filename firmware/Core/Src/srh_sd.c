/* Cyclone Console - microSD card on SDMMC1, with FatFs on top. Read-only.
 *
 * 4-bit bus: CK PC12, CMD PD2, D0-D3 PC8-PC11 (AF12); card detect PD3, low = card in. The bus runs at 22.9 MHz
 * (137.5 MHz / 6), or 34.4 MHz after the switch to high speed. The card's supply is always on: insert or remove a
 * card only with the board off.
 *
 * SDMMC1's DMA reaches AXI SRAM and nothing else, so other destinations go through a bounce buffer there. */
#include "srh_sd.h"
#include "srh_wdg.h"
#include "srh_arena.h"
#include "srh_sram.h"
#include "stm32h7xx_hal.h"
#include "ff.h"
#include "diskio.h"
#include <string.h>

volatile uint32_t g_sd_cmd     = 0U;
volatile uint32_t g_sd_present = 0U;
volatile uint32_t g_sd_step    = 0U;
volatile uint32_t g_sd_err     = 0U;
volatile uint32_t g_sd_runs    = 0U;

volatile uint32_t g_sd_type     = 0xFFFFFFFFU;  /* 0 SDSC, 1 SDHC / SDXC, 3 secured */
volatile uint32_t g_sd_ver      = 0xFFFFFFFFU;  /* 0 = v1.x, 1 = v2.0 and later */
volatile uint32_t g_sd_blocks   = 0U;           /* capacity in 512-byte blocks */
volatile uint32_t g_sd_speedcls = 0U;           /* [7:0] speed class code, [15:8] UHS grade, [23:16] video class */
volatile uint32_t g_sd_clkcr    = 0U;           /* SDMMC1->CLKCR after the start */
volatile uint32_t g_sd_init_ms  = 0U;
volatile uint32_t g_sd_hs       = 0U;           /* 1 = high speed */
volatile uint32_t g_sd_fr       = 0U;           /* FRESULT of the call that failed */
volatile uint32_t g_sd_fstype   = 0U;           /* 1 FAT12, 2 FAT16, 3 FAT32 */
volatile uint32_t g_sd_csize    = 0U;           /* sectors per cluster */
volatile uint32_t g_sd_dread    = 0U;           /* disk_read calls */
volatile uint32_t g_sd_bounced  = 0U;           /* of these, through the bounce buffer */
volatile uint32_t g_sd_xfer_err = 0U;           /* DMA errors and timeouts */

#define SD_BOUNCE_SECTORS 8U
SRH_AXI_BSS static uint8_t  s_sec[512];
SRH_AXI_BSS static uint8_t  s_bounce[SD_BOUNCE_SECTORS * 512U];
SRH_AXI_BSS static FATFS    s_fs;
SRH_AXI_BSS static FIL      s_fil;
SRH_AXI_BSS static uint32_t s_chunk[16384U / 4U];
static SD_HandleTypeDef  s_hsd;
static uint32_t          s_mounted = 0U;
static volatile uint32_t s_rx_done = 0U, s_rx_err = 0U;

/* called by HAL_SD_Init */
void HAL_SD_MspInit(SD_HandleTypeDef *hsd)
{
    GPIO_InitTypeDef g = { 0 };
    (void)hsd;
    __HAL_RCC_SDMMC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;           /* 47 k pull-ups on the board */
    g.Speed     = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF12_SDMMC1;
    g.Pin       = GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_10 | GPIO_PIN_11 | GPIO_PIN_12;
    HAL_GPIO_Init(GPIOC, &g);
    g.Pin       = GPIO_PIN_2;
    HAL_GPIO_Init(GPIOD, &g);
    HAL_NVIC_SetPriority(SDMMC1_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(SDMMC1_IRQn);
}

void SrhSd_Init(void)
{
    GPIO_InitTypeDef g = { 0 };
    __HAL_RCC_GPIOD_CLK_ENABLE();
    g.Pin   = GPIO_PIN_3;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_NOPULL;               /* pull-up on the board */
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &g);
}

static void fail(uint32_t step)
{
    g_sd_err  = s_hsd.ErrorCode;
    g_sd_step = 0x80U | step;
}

static void ffail(uint32_t step, FRESULT fr)
{
    g_sd_fr   = (uint32_t)fr;
    fail(step);
}

static int bringup(void)
{
    g_sd_runs = g_sd_runs + 1U;
    g_sd_err  = 0U;
    g_sd_step = 1U;
    if (s_hsd.State != HAL_SD_STATE_RESET) (void)HAL_SD_DeInit(&s_hsd);
    memset(&s_hsd, 0, sizeof(s_hsd));
    s_hsd.Instance                 = SDMMC1;
    s_hsd.Init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
    s_hsd.Init.ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE;
    s_hsd.Init.BusWide             = SDMMC_BUS_WIDE_4B;
    s_hsd.Init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
    s_hsd.Init.ClockDiv            = 3U;     /* 22.9 MHz */
    const uint32_t t0 = HAL_GetTick();
    if (HAL_SD_Init(&s_hsd) != HAL_OK) { fail(1U); return 0; }
    g_sd_init_ms = HAL_GetTick() - t0;

    g_sd_step = 2U;
    HAL_SD_CardInfoTypeDef ci;
    HAL_SD_CardStatusTypeDef cs;
    (void)HAL_SD_GetCardInfo(&s_hsd, &ci);
    g_sd_type   = ci.CardType;
    g_sd_ver    = ci.CardVersion;
    g_sd_blocks = ci.LogBlockNbr;
    if (HAL_SD_GetCardStatus(&s_hsd, &cs) != HAL_OK) { fail(2U); return 0; }
    g_sd_speedcls = (uint32_t)cs.SpeedClass | ((uint32_t)cs.UhsSpeedGrade << 8) | ((uint32_t)cs.VideoSpeedClass << 16);
    g_sd_clkcr  = SDMMC1->CLKCR;

    g_sd_step = 3U;
    if (HAL_SD_ReadBlocks(&s_hsd, s_sec, 0U, 1U, 1000U) != HAL_OK) { fail(3U); return 0; }
    g_sd_step = 0x10U;
    return 1;
}

void SDMMC1_IRQHandler(void) { HAL_SD_IRQHandler(&s_hsd); }
void HAL_SD_RxCpltCallback(SD_HandleTypeDef *hsd) { (void)hsd; s_rx_done = 1U; }
void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd) { (void)hsd; s_rx_err = 1U; }

/* AXI SRAM, whole cache lines */
static int idma_reachable(const void *p, uint32_t len)
{
    const uint32_t a = (uint32_t)p;
    return (a >= 0x24000000U) && ((a + len) <= (0x24000000U + (320U * 1024U))) && ((a & 31U) == 0U) && ((len & 31U) == 0U);
}

static int wait_transfer_state(void)
{
    const uint32_t t0 = HAL_GetTick();
    while (HAL_SD_GetCardState(&s_hsd) != HAL_SD_CARD_TRANSFER)
    {
        if ((HAL_GetTick() - t0) > 1000U) return 0;
    }
    return 1;
}

static DRESULT read_blocks(uint8_t *buf, uint32_t sector, uint32_t count)
{
    const uint32_t len = count * 512U;
    SCB_InvalidateDCache_by_Addr((uint32_t *)buf, (int32_t)len);
    s_rx_done = 0U;
    s_rx_err  = 0U;
    if (HAL_SD_ReadBlocks_DMA(&s_hsd, buf, sector, count) != HAL_OK) return RES_ERROR;
    const uint32_t t0 = HAL_GetTick();
    while ((s_rx_done == 0U) && (s_rx_err == 0U))
    {
        if ((HAL_GetTick() - t0) > 5000U) { (void)HAL_SD_Abort(&s_hsd); s_rx_err = 1U; }
    }
    /* again: the CPU may have read ahead into the buffer meanwhile */
    SCB_InvalidateDCache_by_Addr((uint32_t *)buf, (int32_t)len);
    if (s_rx_err != 0U) { g_sd_xfer_err = g_sd_xfer_err + 1U; return RES_ERROR; }
    return wait_transfer_state() ? RES_OK : RES_ERROR;
}

/* ---- FatFs disk interface (diskio.h): one read-only drive ---- */

DSTATUS disk_status(BYTE pdrv)
{
    return ((pdrv == 0U) && (s_hsd.State == HAL_SD_STATE_READY)) ? 0U : STA_NOINIT;
}

DSTATUS disk_initialize(BYTE pdrv)
{
    return disk_status(pdrv);   /* bringup() starts the card, never FatFs */
}

DRESULT disk_read(BYTE pdrv, BYTE *buff, DWORD sector, UINT count)
{
    if (disk_status(pdrv) != 0U) return RES_NOTRDY;
    SrhWdg_Beat();                     /* a long load is not a hang */
    g_sd_dread = g_sd_dread + 1U;
    if (idma_reachable(buff, (uint32_t)count * 512U)) return read_blocks(buff, sector, count);
    g_sd_bounced = g_sd_bounced + 1U;
    while (count > 0U)
    {
        const uint32_t n = (count < SD_BOUNCE_SECTORS) ? count : SD_BOUNCE_SECTORS;
        if (read_blocks(s_bounce, sector, n) != RES_OK) return RES_ERROR;
        memcpy(buff, s_bounce, n * 512U);
        buff += n * 512U;
        sector += n;
        count -= n;
    }
    return RES_OK;
}

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void *buff)
{
    if (disk_status(pdrv) != 0U) return RES_NOTRDY;
    switch (cmd)
    {
    case CTRL_SYNC:        return RES_OK;
    case GET_SECTOR_COUNT: *(DWORD *)buff = s_hsd.SdCard.LogBlockNbr; return RES_OK;
    case GET_SECTOR_SIZE:  *(WORD *)buff = 512U; return RES_OK;
    case GET_BLOCK_SIZE:   *(DWORD *)buff = 1U; return RES_OK;
    default:               return RES_PARERR;
    }
}

/* The HAL's speed switch leaves two things undone: the block length and the bus clock. */
static void highspeed(void)
{
    g_sd_step = 0x20U;
    if (s_hsd.State != HAL_SD_STATE_READY) { fail(0x21U); return; }
    if (HAL_SD_ConfigSpeedBusOperation(&s_hsd, SDMMC_SPEED_MODE_HIGH) != HAL_OK) { fail(0x22U); return; }
    const uint32_t e = SDMMC_CmdBlockLength(SDMMC1, 512U);
    if (e != HAL_SD_ERROR_NONE) { s_hsd.ErrorCode |= e; fail(0x23U); return; }
    if (!wait_transfer_state()) { fail(0x24U); return; }
    MODIFY_REG(SDMMC1->CLKCR, SDMMC_CLKCR_CLKDIV, 2U);   /* 34.4 MHz */
    s_hsd.Init.ClockDiv = 2U;
    g_sd_clkcr = SDMMC1->CLKCR;
    g_sd_hs    = 1U;
    g_sd_step  = 0x30U;
}

static int mount(void)
{
    if (s_mounted) return 1;
    const FRESULT fr = f_mount(&s_fs, "", 1U);
    if (fr != FR_OK) { ffail(0x41U, fr); return 0; }
    s_mounted = 1U;
    g_sd_fstype = s_fs.fs_type;
    g_sd_csize  = s_fs.csize;
    return 1;
}

/* PSRAM is written in whole 8-byte units (SrhArena_CopyIn), so files go through s_chunk. */
const void *SrhSd_LoadFile(const char *name, uint32_t *bytes)
{
    if (bytes != NULL) *bytes = 0U;
    if (g_sd_present == 0U) { g_sd_err = 0xCDU; g_sd_step = 0x80U; return NULL; }
    if ((s_hsd.State != HAL_SD_STATE_READY) && !bringup()) return NULL;
    g_sd_step = 0x81U;
    g_sd_fr = 0U;
    if (!mount()) return NULL;
    FRESULT fr = f_open(&s_fil, name, FA_READ);
    if (fr != FR_OK) { ffail(0x81U, fr); return NULL; }
    const uint32_t size = (uint32_t)f_size(&s_fil);
    uint8_t *const dst = (uint8_t *)SrhArena_Alloc(size);
    if (dst == NULL) { (void)f_close(&s_fil); g_sd_step = 0x80U | 0x82U; return NULL; }   /* no room */
    uint32_t off = 0U;
    while (off < size)
    {
        UINT br = 0U;
        const uint32_t want = ((size - off) < sizeof(s_chunk)) ? (size - off) : (uint32_t)sizeof(s_chunk);
        fr = f_read(&s_fil, s_chunk, want, &br);
        if ((fr != FR_OK) || (br != want)) { (void)f_close(&s_fil); ffail(0x83U, fr); return NULL; }
        SrhArena_CopyIn(dst + off, s_chunk, br);
        off += br;
    }
    (void)f_close(&s_fil);
    g_sd_step = 0x90U;
    if (bytes != NULL) *bytes = size;
    return dst;
}

int SrhSd_LoadFileTo(const char *name, void *dst, uint32_t cap, uint32_t *bytes, uint32_t *fnv)
{
    if (bytes != NULL) *bytes = 0U;
    if (fnv != NULL) *fnv = 0U;
    if (((uintptr_t)dst & 7U) != 0U) { g_sd_step = 0x80U | 0xA4U; return 0; }
    if (g_sd_present == 0U) { g_sd_err = 0xCDU; g_sd_step = 0x80U; return 0; }
    if ((s_hsd.State != HAL_SD_STATE_READY) && !bringup()) return 0;
    g_sd_step = 0xA1U;
    g_sd_fr = 0U;
    if (!mount()) return 0;
    FRESULT fr = f_open(&s_fil, name, FA_READ);
    if (fr != FR_OK) { ffail(0xA1U, fr); return 0; }
    const uint32_t size = (uint32_t)f_size(&s_fil);
    if (((size + 7U) & ~7U) > cap) { (void)f_close(&s_fil); g_sd_step = 0x80U | 0xA2U; return 0; }
    uint8_t *const d = (uint8_t *)dst;
    uint32_t h = 0x811C9DC5U;
    uint32_t off = 0U;
    while (off < size)
    {
        UINT br = 0U;
        const uint32_t want = ((size - off) < sizeof(s_chunk)) ? (size - off) : (uint32_t)sizeof(s_chunk);
        fr = f_read(&s_fil, s_chunk, want, &br);
        if ((fr != FR_OK) || (br != want)) { (void)f_close(&s_fil); ffail(0xA3U, fr); return 0; }
        const uint8_t *const c8 = (const uint8_t *)s_chunk;
        for (uint32_t k = 0U; k < br; k += 4U)
        {
            uint32_t w = 0U;
            for (uint32_t b = 0U; (b < 4U) && ((k + b) < br); b++) { w |= (uint32_t)c8[k + b] << (8U * b); }
            h = (h ^ w) * 16777619U;
        }
        SrhArena_CopyIn(d + off, s_chunk, br);
        off += br;
    }
    (void)f_close(&s_fil);
    g_sd_step = 0xB0U;
    if (bytes != NULL) *bytes = size;
    if (fnv != NULL) *fnv = h;
    return 1;
}

void SrhSd_Poll(void)
{
    g_sd_present = (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_3) == GPIO_PIN_SET) ? 0U : 1U;
    const uint32_t cmd = g_sd_cmd;
    if (cmd == 0U) return;
    g_sd_cmd = 0U;
    if (((cmd & 0x100U) == 0U) && (g_sd_present == 0U))
    {
        g_sd_err  = 0xCDU;
        g_sd_step = 0x80U;
        return;
    }
    switch (cmd & 0xFFU)
    {
    case 1U: s_mounted = 0U; g_sd_hs = 0U; (void)bringup(); break;
    case 3U: highspeed(); break;
    default: break;
    }
}
