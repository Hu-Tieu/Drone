#ifndef DRIVERS_SENSOR_ADC_H_
#define DRIVERS_SENSOR_ADC_H_

#include <stdint.h>
#include "stm32f4xx_hal.h"
#include "5_Supervisor/fault_report.h"

/* ============================================================
 *                           CONFIG
 * ============================================================ */

#define ADC_BUFFER_LENGTH     512U
#define BATTERY_LPF_ALPHA      0.1f
#define BATTERY_BUF_HALF 0U
#define BATTERY_BUF_FULL 1U
#define R_TOP                 4.59f
#define R_BOTTOM              0.99f
#define BATTERY_VDDA_MIN      3.0f
#define BATTERY_VDDA_MAX      3.6f
#define BATTERY_VBAT_MAX      14.0f
/* ============================================================
 *                            API
 * ============================================================ */

void Battery_Init(void);
HAL_StatusTypeDef Battery_Reinit(void);
DrvStatus_t Battery_Read(float *vbat, uint8_t channel, uint32_t *detail);

#endif