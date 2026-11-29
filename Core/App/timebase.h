#ifndef APP_TIMEBASE_H_
#define APP_TIMEBASE_H_

/* Dong ho do thoi gian do phan giai cao: DWT CYCCNT (dem chu ky CPU, 180 MHz).
 *   - 1 chu ky = 5.6 ns, doc ~1 chu ky, khong ton timer phan cung.
 *   - 32 bit -> quay vong sau 2^32 / 180 MHz = 23.8 s. Hieu (now - prev) kieu
 *     uint32_t van dung qua 1 lan quay vong, nen chi dung de do KHOANG thoi gian
 *     ngan (dt giua 2 mau / 2 lan chay vong), khong lam dong ho tuyet doi.
 *   - Dong ho tuyet doi (telemetry, timeout) van dung HAL_GetTick() [ms]. */

#include "stm32f4xx.h"
#include <stdint.h>

/* Bat CYCCNT neu chua bat. KHONG xoa bo dem khi da chay (debugger / lan goi
 * truoc) de khong lam hong cac moc thoi gian dang dung. */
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

/* Khoang thoi gian [s] tu moc `since` toi `now` (ca hai la Timebase_Cycles()). */
static inline float Timebase_ElapsedS(uint32_t now, uint32_t since)
{
    return (float)(now - since) / (float)SystemCoreClock;
}

#endif /* APP_TIMEBASE_H_ */
