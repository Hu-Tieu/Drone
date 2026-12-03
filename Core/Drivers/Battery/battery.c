#include "adc.h"
#include "battery.h"
#include "tim.h"
#include "stm32f4xx_hal.h"
#include <string.h>

static uint16_t adc_buffer[ADC_BUFFER_LENGTH];
static float vbat_filtered = 0.0f;

/* ============================================================
 *                            INIT
 * ============================================================ */

void Battery_Init(void)
{
    HAL_TIM_Base_Start(&htim8);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, ADC_BUFFER_LENGTH);
}

HAL_StatusTypeDef Battery_Reinit(void)
{
    HAL_StatusTypeDef status;

    status = HAL_TIM_Base_Stop(&htim8);
    if (status != HAL_OK)
        return status;

    status = HAL_ADC_Stop_DMA(&hadc1);
    if (status != HAL_OK)
        return status;

    memset(adc_buffer, 0, sizeof(adc_buffer));
    vbat_filtered = 0.0f;

    status = HAL_TIM_Base_Start(&htim8);
    if (status != HAL_OK)
        return status;

    return HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_buffer, ADC_BUFFER_LENGTH);
}

/* ============================================================
 *                          PROCESS
 * ============================================================ */

DrvStatus_t Battery_Read(float *vbat, uint8_t channel, uint32_t *detail)
{
    if ((vbat == NULL) || (channel > 1U))
        return DRV_ERR_PARAM;

    const uint32_t start = (channel == 0U) ? 0U : ADC_BUFFER_LENGTH / 2U;
    const uint32_t end   = start + ADC_BUFFER_LENGTH / 2U;

    uint32_t sum_vbat = 0U;
    uint32_t sum_vref = 0U;

    for (uint32_t i = start; i < end; i += 2U)
    {
        sum_vbat += adc_buffer[i];
        sum_vref += adc_buffer[i + 1U];
    }

    const float samples = ADC_BUFFER_LENGTH / 4.0f;
    const float raw_vbat_avg = (float)sum_vbat / samples;
    const float raw_vref_avg = (float)sum_vref / samples;

    const float vdda = (raw_vref_avg > 0.0f) ?
                       3.3f * ((float)(*VREFINT_CAL_ADDR) / raw_vref_avg) : 0.0f;

    const float divider_gain = (R_TOP + R_BOTTOM) / R_BOTTOM;
    const float adc_scale = divider_gain / 4095.0f;
    const float vbat_new = raw_vbat_avg * vdda * adc_scale;

    if (!((vdda >= BATTERY_VDDA_MIN) && (vdda <= BATTERY_VDDA_MAX) &&
          (vbat_new >= 0.0f) && (vbat_new <= BATTERY_VBAT_MAX)))
    {
        if (detail != NULL)
        {
            const float vb = (vbat_new > 65.535f) ? 65.535f : ((vbat_new > 0.0f) ? vbat_new : 0.0f);
            const float vd = (vdda > 65.535f) ? 65.535f : ((vdda > 0.0f) ? vdda : 0.0f);
            *detail = ((uint32_t)(vd * 1000.0f) << 16) | (uint32_t)(vb * 1000.0f);
        }
        return DRV_ERR_DATA;
    }

    vbat_filtered =
        (1.0f - BATTERY_LPF_ALPHA) * vbat_filtered +
        BATTERY_LPF_ALPHA * vbat_new;

    *vbat = vbat_filtered;
    return DRV_OK;
}
