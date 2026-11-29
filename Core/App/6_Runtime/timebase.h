#ifndef APP_TIMEBASE_H_
#define APP_TIMEBASE_H_

#include "stm32f4xx.h"
#include <stdint.h>

static inline void Timebase_Init(void)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0U;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    }
}

static inline uint32_t Timebase_Cycles(void)
{
    return DWT->CYCCNT;
}

static inline float Timebase_ElapsedS(uint32_t now, uint32_t since)
{
    return (float)(now - since) / (float)SystemCoreClock;
}

#endif
