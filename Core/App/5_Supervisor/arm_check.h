#ifndef APP_5_SUPERVISOR_ARM_CHECK_H_
#define APP_5_SUPERVISOR_ARM_CHECK_H_

#include <stdint.h>
#include "flight_types.h"

/* ============================================================
 *                      ARM BLOCK BITS
 * ============================================================ */
#define ARM_BLK_NO_PERMIT       0x01U
#define ARM_BLK_BARO_STALE      0x02U
#define ARM_BLK_IMU_STALL_CUT   0x04U
#define ARM_BLK_ADC             0x08U
#define ARM_BLK_IMU_RECENT      0x10U
#define ARM_BLK_VBAT_LOW        0x20U
#define ARM_BLK_SETUP           0x40U
#define ARM_BLK_REARM           0x80U

#define ARM_BLK_PERMIT_MASK     ((uint8_t)~(ARM_BLK_NO_PERMIT | ARM_BLK_REARM))

#define ARM_BARO_STALE_MS       300U
#define ARM_IMU_RECENT_MS       5000U

void    ArmCheck_Update(const ControlSystem_t *sys, uint32_t now_ms);
uint8_t ArmCheck_Mask(void);
uint8_t ArmCheck_Grant(void);
void    ArmCheck_Consume(void);

#endif
