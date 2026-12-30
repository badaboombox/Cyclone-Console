/* Cyclone Console - boot sequence, clocks and main loop.
 *
 * STM32H723 at 550 MHz (50 MHz oscillator shared with the FPGA), 275 MHz AHB, 137.5 MHz APB. The FPGA does the
 * drawing; this side runs the OpenGL driver, the sound and the board's housekeeping. */
#include "main.h"
#include "rixgl_glue.h"
#include "srh_analog.h"
#include "srh_audio.h"
#include "srh_backlight.h"
#include "srh_batt.h"
#include "srh_btn.h"
#include "srh_fmc.h"
#include "srh_fpga.h"
#include "srh_frame.h"
#include "srh_hud.h"
#include "srh_mpu.h"
#include "srh_power.h"
#include "srh_psram.h"
#include "srh_sd.h"
#include "srh_snd.h"
#include "srh_sram.h"
#include "srh_system.h"
#include "srh_wdg.h"

volatile int32_t  g_rixgl_rc     = -2;   /* RixGL_Init: 0 = ok, -2 = never called */
volatile uint32_t g_rixgl_frames = 0;
volatile uint32_t g_cyc_draw = 0;        /* CPU cycles: building the frame */
volatile uint32_t g_cyc_swap = 0;        /* CPU cycles: handing it over, waits included */

static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);   /* the board has no SMPS inductor */

  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSIState = RCC_HSI_OFF;
  RCC_OscInitStruct.CSIState = RCC_CSI_OFF;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 5;      /* 50 MHz / 5 = 10 MHz */
  RCC_OscInitStruct.PLL.PLLN = 55;     /* x 55 = 550 MHz */
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  RCC_OscInitStruct.PLL.PLLP = 1;      /* SYSCLK 550 MHz */
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLQ = 4;      /* SD card kernel clock 137.5 MHz */
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_HCLK |
                                 RCC_CLOCKTYPE_D1PCLK1 | RCC_CLOCKTYPE_PCLK1 |
                                 RCC_CLOCKTYPE_PCLK2 | RCC_CLOCKTYPE_D3PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;   /* 275 MHz */
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;  /* 137.5 MHz */
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_7) != HAL_OK)
  {
    Error_Handler();
  }
}

void Error_Handler(void)
{
  __disable_irq();
  SrhAudio_FaultStop();   /* or the DMA would loop the last sound */
  while (1) {}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_0) SrhFrame_VblankIrq();    /* PA0, from the FPGA */
  if (GPIO_Pin == GPIO_PIN_1) SrhPower_ButtonEdge();   /* PA1, from the LTC2954 */
}

int main(void)
{
  SCB_EnableICache();
  SrhSystem_StartCycleCounter();
  HAL_Init();
  SrhPower_RecordBoot();
  SrhMpu_Init();
  SCB_EnableDCache();
  SystemClock_Config();
  SrhFmc_Init();
  SrhPsram_Init();

  /* The MCU boots in milliseconds, the FPGA takes seconds to load: nothing may touch it before it is ready. */
  SrhBacklight_Init(SRH_BL_BOOT_PM);
  (void)SrhFpga_WaitReady();
  SrhFpga_CheckLink();

  SrhPsram_ReadId();
  SrhFpga_InitDisplay();
  SrhFpga_InitVblankIrq();
  SrhPower_Init();
  SrhPsram_Map();
  SrhMpu_CachePsram();
  SrhSram_Verify();

  SrhBtn_Init();
  SrhSd_Init();       /* the card itself is only touched when a file is loaded */
  SrhAnalog_Init();
  SrhAudio_Init();
  SrhSnd_Init();

  if (g_fpga_id_bad == 0U)
  {
    g_rixgl_rc = (int32_t)RixGL_Init(320U, 192U);
  }
  SrhFpga_ShowLayers((g_fpga_id_bad == 0U) ? 1U : 0U);
  SrhWdg_Start();     /* from here on a hang resets the MCU */

  while (1)
  {
    SrhWdg_Beat();
    SrhWdg_Poll();
    SrhBtn_Poll();
    SrhSd_Poll();
    SrhBacklight_Poll();
    SrhAnalog_PollVolume();
    SrhAudio_Poll();
    SrhSnd_Poll();
    SrhFrame_MeasureFps();
    SrhAnalog_Poll();
    SrhSystem_CheckStack();

    SrhFrame_WaitVblank();
    SrhHud_Frame(g_vblank_count);   /* sprites may only change right after vblank */
    if (g_fpga_id_bad != 0U)
    {
      SrhHud_Refusal(g_vblank_count, g_fpga_id, SRH_INTERFACE_ID_EXPECT);
    }
    else
    {
      SrhHud_Battery(g_vblank_count, SrhBatt_Message(HAL_GetTick()));
      SrhFrame_Pace();

      static float ang = 0.0f;
      ang += 2.0f;
      if (ang >= 360.0f) ang -= 360.0f;

      const uint32_t c0 = DWT->CYCCNT;
      RixGL_DrawFrame(ang);
      const uint32_t c1 = DWT->CYCCNT;
      RixGL_SwapDisplayList();
      const uint32_t c2 = DWT->CYCCNT;
      g_cyc_draw = c1 - c0;
      g_cyc_swap = c2 - c1;
      g_rixgl_frames++;
      SrhFrame_Issued();
    }

    SrhPower_Poll();
  }
}
