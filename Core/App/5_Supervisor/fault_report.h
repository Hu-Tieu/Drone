#ifndef APP_5_SUPERVISOR_FAULT_REPORT_H_
#define APP_5_SUPERVISOR_FAULT_REPORT_H_

#include <stdint.h>
#include "main.h"

/* ============================================================
 *                      DRIVER STATUS
 * ============================================================ */
typedef enum {
    DRV_OK = 0,
    DRV_ERR_BUS,
    DRV_ERR_TIMEOUT,
    DRV_ERR_BUSY,
    DRV_ERR_NACK,
    DRV_ERR_DATA,
    DRV_ERR_STALE,
    DRV_ERR_PARAM,
    DRV_ERR_NOT_INIT,
} DrvStatus_t;

/* ============================================================
 *                      FAULT SOURCES
 * ============================================================ */
typedef enum {
    FAULT_I2C3 = 0,
    FAULT_FMPI2C1,
    FAULT_SPI1,
    FAULT_UART_GPS,
    FAULT_ADC,

    FAULT_IMU_INIT,
    FAULT_IMU_START,
    FAULT_IMU_DROP,
    FAULT_IMU_GAP,
    FAULT_IMU_STALL,
    FAULT_BARO_STALE,
    FAULT_TOF_DMA,
    FAULT_TOF_STALL,
    FAULT_GPS_PROTO,
    FAULT_GPS_LINK,
    FAULT_RF_MAX_RT,
    FAULT_RF_TX_STUCK,
    FAULT_RC_RESTART,
    FAULT_LOOP_OVERRUN,
    FAULT_TOF_INIT,
    FAULT_RC_FAILSAFE,
    FAULT_HEALTH,

    FAULT_N
} FaultSrc_t;

_Static_assert(FAULT_N <= 32, "fault bits must fit uint32_t");

/* ============================================================
 *                      DETAIL CODES
 * ============================================================ */
#define FAULT_DET_IMU_DROP_PENDING   1U
#define FAULT_DET_IMU_DROP_QUEUE     2U

#define FAULT_DET_IMU_STALL_CUT      0x80000000UL
#define FAULT_DET_IMU_PMU            0x00010000UL
#define FAULT_DET_IMU_RESTART        0x00020000UL

#define FAULT_DET_TOF_TX_DMA         1U
#define FAULT_DET_TOF_HIST_DMA       2U

#define FAULT_DET_GPS_CK             1U
#define FAULT_DET_GPS_OVERSIZE       2U
#define FAULT_DET_GPS_NAK            3U
#define FAULT_DET_GPS_RX_OVERFLOW    4U

#define FAULT_DET_GPS_INIT           0x80000000UL
#define FAULT_DET_GPS_NAV_FALLBACK   0x40000000UL

#define FAULT_DET_RF_READBACK        0x80000000UL

typedef struct {
    uint16_t count;
    uint8_t  last_code;
    uint32_t last_detail;
    uint32_t last_ms;
} FaultEntry_t;

typedef struct {
    uint32_t     latched;
    FaultEntry_t e[FAULT_N];
} FaultLog_t;

extern FaultLog_t g_fault;

/* ============================================================
 *                           API
 * ============================================================ */
void Fault_Report(FaultSrc_t src, DrvStatus_t code, uint32_t detail);
DrvStatus_t Fault_Hal(FaultSrc_t src, HAL_StatusTypeDef st, uint32_t detail);
uint32_t Fault_Latched(void);
void Fault_Clear(uint32_t mask);
const FaultEntry_t *Fault_Get(FaultSrc_t src);
uint8_t Fault_Snapshot(FaultSrc_t src, FaultEntry_t *out);

static inline DrvStatus_t Fault_FromHal(HAL_StatusTypeDef st)
{
    switch (st)
    {
    case HAL_OK:      return DRV_OK;
    case HAL_BUSY:    return DRV_ERR_BUSY;
    case HAL_TIMEOUT: return DRV_ERR_TIMEOUT;
    default:          return DRV_ERR_BUS;
    }
}

#endif
