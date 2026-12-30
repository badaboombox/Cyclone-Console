/* Cyclone Console - the FPGA as the firmware sees it: 16-bit registers on FMC bank 1.
 *
 *   0x60000000  registers        rtl/fmc/gpu_regfile.v
 *   0x60000200  command stream   two half-words = one 32-bit word for the 3D core's FIFO
 *   0x60000400  SDRAM upload     write only: the MCU cannot read the FPGA's SDRAM
 *   0x60000600  status           read only, rtl/fmc/fmc_bridge.v */
#ifndef SRH_FPGA_H
#define SRH_FPGA_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define FPGA_REG16(a)              ((volatile uint16_t *)(a))

/* registers */
#define FPGA_REG_CTRL_ADDR         FPGA_REG16(0x60000000U)   /* 0x00 layer enables, latched at vblank */
#define FPGA_REG_BACKDROP_ADDR     FPGA_REG16(0x60000040U)   /* 0x20 RGB565 */
#define FPGA_REG_T3D_PRI_ADDR      FPGA_REG16(0x60000046U)   /* 0x23 priority of the 3D layer, 0 = front */
#define FPGA_REG_T3D_BASE_LO       FPGA_REG16(0x6000004AU)   /* 0x25 */
#define FPGA_REG_T3D_BASE_HI       FPGA_REG16(0x6000004CU)   /* 0x26 */
#define FPGA_REG_SPR_TBASE_LO      FPGA_REG16(0x6000004EU)   /* 0x27 sprite tiles, SDRAM word address */
#define FPGA_REG_SPR_TBASE_HI      FPGA_REG16(0x60000050U)   /* 0x28 */
#define FPGA_REG_OAM_ADDR          FPGA_REG16(0x60000084U)   /* 0x42 32-bit word index: entry x 2 */
#define FPGA_REG_OAM_DATA          FPGA_REG16(0x60000086U)   /* 0x43 low then high half, auto-increment */
#define FPGA_REG_SOFT3D_ADDR       FPGA_REG16(0x60000094U)   /* 0x4A write 1 = reset the 3D side */

#define FPGA_CTRL_T3D_EN           (1U << 5)
#define FPGA_CTRL_DISPLAY_EN       (1U << 8)

/* windows */
#define FPGA_STREAM_ADDR           FPGA_REG16(0x60000200U)
#define FPGA_SDRAM_PTR_LO          FPGA_REG16(0x60000400U)
#define FPGA_SDRAM_PTR_HI          FPGA_REG16(0x60000402U)
#define FPGA_SDRAM_DATA            FPGA_REG16(0x60000404U)

/* status */
#define FPGA_STATUS_FREEWORDS_ADDR FPGA_REG16(0x60000600U)   /* free words in the command FIFO */
#define FPGA_STATUS_FLAGS_ADDR     FPGA_REG16(0x60000602U)
#define FPGA_STATUS_SWAPS_ADDR     FPGA_REG16(0x60000612U)   /* [7:0] 3D frames put on screen */
#define FPGA_STATUS_DIETEMP_ADDR   FPGA_REG16(0x60000640U)   /* FPGA temperature code */
#define FPGA_STATUS_SWAPTAG_ADDR   FPGA_REG16(0x6000067CU)   /* swap-tag errors, 0 = healthy */
#define FPGA_STATUS_SWAPTAG2_ADDR  FPGA_REG16(0x6000067EU)   /* low byte 0 = healthy */
#define FPGA_STATUS_ID_ADDR        FPGA_REG16(0x60000698U)   /* interface ID */

#define FPGA_FIFO_WORDS            512U
#define FPGA_FLAG_SDRAM_INIT_DONE  (1U << 0)
#define FPGA_FLAG_SOFT3D_BUSY      (1U << 7)

/* The interface this firmware is written for (fmc_bridge.v SRH_INTERFACE_ID). With any other bitstream the firmware
 * leaves the 3D side alone and shows both numbers on the screen. */
#define SRH_INTERFACE_ID_EXPECT    0x0002U

uint8_t SrhFpga_WaitReady(void);          /* waits for the bitstream and the SDRAM; 0 = timed out */
void    SrhFpga_CheckLink(void);          /* FIFO size, status flags, interface ID */
void    SrhFpga_InitDisplay(void);        /* readout glyphs and palettes, display on with every layer off */
void    SrhFpga_InitVblankIrq(void);
void    SrhFpga_ShowLayers(uint32_t t3d); /* sprites on, plus the 3D layer if t3d */

extern volatile uint16_t g_fpga_status_freewords;
extern volatile uint16_t g_fpga_status_flags;
extern volatile int      g_fmc_link_ok;
extern volatile uint16_t g_fpga_id;
extern volatile uint32_t g_fpga_id_bad;         /* 1 = wrong interface ID */
extern volatile uint8_t  g_fpga_done_timeout;
extern volatile uint8_t  g_sdram_wait_timeout;

#ifdef __cplusplus
}
#endif
#endif /* SRH_FPGA_H */
