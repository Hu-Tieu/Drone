/* ============================================================
 *                 IWDG + DUNG MOTOR KHI LOI
 * ============================================================ */
#include "5_Supervisor/system_watchdog.h"
#include "main.h"
#include "PWM/PWM.h"

#define SAFETY_IWDG_PRESCALER   4U
#define SAFETY_IWDG_RELOAD      499U

void Safety_StopMotorsRaw(void)
{
  TIM2->CCR1 = CCR_MIN;
  TIM2->CCR2 = CCR_MIN;
  TIM2->CCR3 = CCR_MIN;
  TIM2->CCR4 = CCR_MIN;
}

void Safety_KickWatchdog(void)
{
  IWDG->KR = 0xAAAAU;
}

void Safety_StartWatchdog(void)
{
  DBGMCU->APB1FZ |= DBGMCU_APB1_FZ_DBG_IWDG_STOP;
  IWDG->KR = 0xCCCCU;
  IWDG->KR = 0x5555U;
  IWDG->PR = SAFETY_IWDG_PRESCALER;
  IWDG->RLR = SAFETY_IWDG_RELOAD;
  const uint32_t start = HAL_GetTick();
  while ((IWDG->SR != 0U) && ((HAL_GetTick() - start) < 50U))
  {
  }
  IWDG->KR = 0xAAAAU;
}

void HAL_Delay(uint32_t Delay)
{
  const uint32_t tickstart = HAL_GetTick();
  uint32_t wait = Delay;
  if (wait < HAL_MAX_DELAY)
    wait += (uint32_t)(uwTickFreq);
  while ((HAL_GetTick() - tickstart) < wait)
  {
    Safety_KickWatchdog();
  }
}
