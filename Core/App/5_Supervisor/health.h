#ifndef APP_5_SUPERVISOR_HEALTH_H_
#define APP_5_SUPERVISOR_HEALTH_H_

#include <stdint.h>
#include "flight_types.h"

/* ============================================================
 *                    HEALTH BITS (1 = OK)
 * ============================================================ */
#define HLT_IMU                 0x01U
#define HLT_BARO                0x02U
#define HLT_TOF                 0x04U
#define HLT_ALT                 0x08U
#define HLT_GPS                 0x10U
#define HLT_RC                  0x20U
#define HLT_BATT                0x40U
#define HLT_EST                 0x80U
#define HLT_ALL                 0xFFU

#define HLT_IMU_MAX_AGE_MS      15U
#define HLT_BARO_MAX_AGE_MS     300U
#define HLT_TOF_MAX_AGE_MS      500U

#define HLT_DEBOUNCE_MS         300U
#define HLT_BATT_DEBOUNCE_MS    2000U

#define HLT_WARN_IDLE           (HLT_IMU | HLT_BARO | HLT_BATT)
#define HLT_WARN_FLIGHT         (HLT_IMU | HLT_BARO | HLT_ALT | HLT_BATT)

void    Health_Update(const ControlSystem_t *sys, uint32_t now_ms);
uint8_t Health_Get(void);
uint8_t Health_Warn(void);

#endif
