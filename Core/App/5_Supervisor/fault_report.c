#include "5_Supervisor/fault_report.h"

FaultLog_t g_fault;

/* ============================================================
 *                         REPORT
 * ============================================================ */
void Fault_Report(FaultSrc_t src, DrvStatus_t code, uint32_t detail)
{
    if ((uint32_t)src >= (uint32_t)FAULT_N)
        return;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    FaultEntry_t *f = &g_fault.e[src];
    if (f->count < 0xFFFFU)
        f->count++;
    f->last_code = (uint8_t)code;
    f->last_detail = detail;
    f->last_ms = HAL_GetTick();
    g_fault.latched |= (1UL << (uint32_t)src);
    __set_PRIMASK(primask);
}

DrvStatus_t Fault_Hal(FaultSrc_t src, HAL_StatusTypeDef st, uint32_t detail)
{
    const DrvStatus_t code = Fault_FromHal(st);
    if (code != DRV_OK)
        Fault_Report(src, code, detail);
    return code;
}

/* ============================================================
 *                          QUERY
 * ============================================================ */
uint32_t Fault_Latched(void)
{
    return g_fault.latched;
}

void Fault_Clear(uint32_t mask)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    g_fault.latched &= ~mask;
    for (uint32_t k = 0U; k < (uint32_t)FAULT_N; k++)
        if ((mask >> k) & 1UL)
            g_fault.e[k] = (FaultEntry_t){ 0 };
    __set_PRIMASK(primask);
}

uint8_t Fault_Snapshot(FaultSrc_t src, FaultEntry_t *out)
{
    if (((uint32_t)src >= (uint32_t)FAULT_N) || (out == 0))
        return 0U;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *out = g_fault.e[src];
    __set_PRIMASK(primask);
    return 1U;
}

const FaultEntry_t *Fault_Get(FaultSrc_t src)
{
    if ((uint32_t)src >= (uint32_t)FAULT_N)
        return 0;
    return &g_fault.e[src];
}
