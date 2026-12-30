#ifndef STM32H7xx_HAL_CONF_H
#define STM32H7xx_HAL_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

/* ########## Module Selection - trimmed to what this build uses ## */
#define HAL_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_EXTI_MODULE_ENABLED
#define HAL_SRAM_MODULE_ENABLED
#define HAL_MDMA_MODULE_ENABLED
#define HAL_OSPI_MODULE_ENABLED
/* microSD on SDMMC1 (srh_sd.c), 3.3 V signalling only */
#define HAL_SD_MODULE_ENABLED
#define USE_SD_TRANSCEIVER            0U

/* ########## Oscillator values ############################################ */
/* 50 MHz oscillator, shared with the FPGA, HSE bypass into PH0 */
#if !defined (HSE_VALUE)
#define HSE_VALUE    ((uint32_t)50000000)
#endif

#if !defined (HSE_STARTUP_TIMEOUT)
#define HSE_STARTUP_TIMEOUT    ((uint32_t)100)
#endif

#if !defined (CSI_VALUE)
#define CSI_VALUE    ((uint32_t)4000000)
#endif

#if !defined (HSI_VALUE)
#define HSI_VALUE    ((uint32_t)64000000)
#endif

#if !defined (LSE_VALUE)
#define LSE_VALUE    ((uint32_t)32768)
#endif

#if !defined (LSE_STARTUP_TIMEOUT)
#define LSE_STARTUP_TIMEOUT    ((uint32_t)5000)
#endif

#if !defined (LSI_VALUE)
#define LSI_VALUE  ((uint32_t)32000)
#endif

#if !defined (EXTERNAL_CLOCK_VALUE)
#define EXTERNAL_CLOCK_VALUE    12288000U
#endif

/* ########## System Configuration ########################################## */
#define  VDD_VALUE                    3300UL
#define  TICK_INT_PRIORITY            ((uint32_t)0x0F)
#define  USE_RTOS                     0
#define  USE_SPI_CRC                  1U

/* ########## Assert Selection ############################################### */
/* #define USE_FULL_ASSERT    1 */

/* Includes ------------------------------------------------------------------*/
#ifdef HAL_RCC_MODULE_ENABLED
  #include "stm32h7xx_hal_rcc.h"
#endif

#ifdef HAL_GPIO_MODULE_ENABLED
  #include "stm32h7xx_hal_gpio.h"
#endif

#ifdef HAL_DMA_MODULE_ENABLED
  #include "stm32h7xx_hal_dma.h"
#endif

#ifdef HAL_EXTI_MODULE_ENABLED
  #include "stm32h7xx_hal_exti.h"
#endif

#ifdef HAL_CORTEX_MODULE_ENABLED
  #include "stm32h7xx_hal_cortex.h"
#endif

#ifdef HAL_FLASH_MODULE_ENABLED
  #include "stm32h7xx_hal_flash.h"
#endif

#ifdef HAL_PWR_MODULE_ENABLED
  #include "stm32h7xx_hal_pwr.h"
#endif

#ifdef HAL_MDMA_MODULE_ENABLED
  #include "stm32h7xx_hal_mdma.h"
#endif

#ifdef HAL_SRAM_MODULE_ENABLED
  #include "stm32h7xx_hal_sram.h"
#endif

#ifdef HAL_OSPI_MODULE_ENABLED
  #include "stm32h7xx_hal_ospi.h"
#endif

#ifdef HAL_SD_MODULE_ENABLED
  #include "stm32h7xx_hal_sd.h"
#endif

/* Exported macro ------------------------------------------------------------*/
#ifdef  USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t *file, uint32_t line);
#else
  #define assert_param(expr) ((void)0U)
#endif

#ifdef __cplusplus
}
#endif

#endif /* STM32H7xx_HAL_CONF_H */
