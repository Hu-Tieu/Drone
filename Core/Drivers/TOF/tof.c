#include "tof.h"
#include "custom_ranging_sensor.h"
#include "vl53lx_api_core.h"
#include "5_Supervisor/fault_report.h"
#include <string.h>

long tof_last_distance_mm = 0;
volatile uint16_t tof_sample_sequence = 0U;

RANGING_SENSOR_ProfileConfig_t Profile;
RANGING_SENSOR_Result_t Result;

static uint8_t TOF_UpdateDistanceFromResult(long *distance)
{
    uint8_t j;
    uint8_t num_targets = (uint8_t)Result.ZoneResult[0].NumberOfTargets;
    int8_t best = -1;
    float best_signal = -1.0f;

    if (num_targets > RANGING_SENSOR_NB_TARGET_PER_ZONE)
    {
        num_targets = RANGING_SENSOR_NB_TARGET_PER_ZONE;
    }

    for (j = 0; j < num_targets; j++) {
        uint32_t status = Result.ZoneResult[0].Status[j];
        uint32_t dist = Result.ZoneResult[0].Distance[j];

        if (dist == 0U) {
            continue;
        }

        if ((status == 0U) || (status == 6U) || (status == 11U)) {
            const float signal = Result.ZoneResult[0].Signal[j];
            if ((best < 0) || (signal > best_signal)) {
                best = (int8_t)j;
                best_signal = signal;
            }
        }
    }

    if (best < 0) {
        return 0U;
    }

    tof_last_distance_mm = (long)Result.ZoneResult[0].Distance[best];
    if (distance != NULL)
    {
        *distance = tof_last_distance_mm;
    }
    return 1U;
}

static uint32_t tof_last_event_ms = 0U;
static uint32_t tof_retry_ms = 0U;
static uint8_t tof_fail_count = 0U;
static const uint16_t tof_backoff_ms[] = { TOF_STALL_TIMEOUT_MS, 1000U, 2000U, 5000U };

static DrvStatus_t tof_drv(int32_t ret)
{
    switch (ret)
    {
    case BSP_ERROR_NONE:                    return DRV_OK;
    case BSP_ERROR_NO_INIT:                 return DRV_ERR_NOT_INIT;
    case BSP_ERROR_WRONG_PARAM:             return DRV_ERR_PARAM;
    case BSP_ERROR_BUSY:                    return DRV_ERR_BUSY;
    case BSP_ERROR_BUS_ACKNOWLEDGE_FAILURE: return DRV_ERR_NACK;
    default:                                return DRV_ERR_BUS;
    }
}

static VL53L3CX_Object_t *TOF_Obj(void)
{
    return (VL53L3CX_Object_t *)CUSTOM_RANGING_CompObj[CUSTOM_VL53L3CX];
}

static int32_t tof_init_steps(void)
{
    int32_t ret;

    tof_last_event_ms = HAL_GetTick();

    ret = CUSTOM_RANGING_SENSOR_Init(CUSTOM_VL53L3CX);
    if (ret != BSP_ERROR_NONE)
    {
        return ret;
    }

    Profile.RangingProfile = RS_MULTI_TARGET_LONG_RANGE;
    Profile.TimingBudget = TIMING_BUDGET;
    Profile.Frequency = (uint32_t) 1000 / TIMING_BUDGET;
    Profile.EnableAmbient = 1;
    Profile.EnableSignal = 1;

    ret = CUSTOM_RANGING_SENSOR_ConfigProfile(CUSTOM_VL53L3CX, &Profile);
    if (ret != BSP_ERROR_NONE)
    {
        return ret;
    }

    ret = CUSTOM_RANGING_SENSOR_Start(CUSTOM_VL53L3CX, RS_MODE_ASYNC_CONTINUOUS);
    tof_last_event_ms = HAL_GetTick();
    return ret;
}

DrvStatus_t TOF_Init(void)
{
    const int32_t ret = tof_init_steps();
    const DrvStatus_t st = tof_drv(ret);
    if (st != DRV_OK)
        Fault_Report(FAULT_TOF_INIT, st, (uint32_t)ret);
    return st;
}

DrvStatus_t TOF_Reinitialize(void)
{
    VL53L3CX_Object_t *obj = TOF_Obj();

    VL53LX_HistDmaAbort();
    if (obj != NULL)
    {
        if (obj->IsRanging != 0U)
            (void)CUSTOM_RANGING_SENSOR_Stop(CUSTOM_VL53L3CX);
        obj->IsRanging = 0U;
        obj->IsInitialized = 0U;
    }

    tof_last_distance_mm = 0;
    tof_sample_sequence = (uint16_t)((tof_sample_sequence ^ 0x4000U) & 0x7FFFU);
    memset(&Result, 0, sizeof(Result));
    return TOF_Init();
}

static int32_t TOF_SoftRestart(void)
{
    VL53L3CX_Object_t *obj = TOF_Obj();

    VL53LX_HistDmaAbort();
    if ((obj == NULL) || (obj->IsInitialized == 0U))
        return BSP_ERROR_NO_INIT;

    if (obj->IsRanging != 0U)
        (void)CUSTOM_RANGING_SENSOR_Stop(CUSTOM_VL53L3CX);
    obj->IsRanging = 0U;

    return CUSTOM_RANGING_SENSOR_Start(CUSTOM_VL53L3CX, RS_MODE_ASYNC_CONTINUOUS);
}

DrvStatus_t TOF_Watchdog(uint32_t now_ms, uint8_t on_ground)
{
    if ((now_ms - tof_last_event_ms) < TOF_STALL_TIMEOUT_MS)
    {
        tof_fail_count = 0U;
        return DRV_OK;
    }

    uint32_t gap = TOF_STALL_TIMEOUT_MS;
    if (on_ground == 0U)
    {
        if (tof_fail_count >= TOF_RETRY_MAX_FLIGHT)
            return DRV_ERR_TIMEOUT;
        const uint8_t n = (uint8_t)(sizeof(tof_backoff_ms) / sizeof(tof_backoff_ms[0]));
        gap = tof_backoff_ms[(tof_fail_count < n) ? tof_fail_count : (uint8_t)(n - 1U)];
    }
    if ((tof_fail_count > 0U) && ((now_ms - tof_retry_ms) < gap))
        return DRV_ERR_STALE;

    const int32_t ret = TOF_SoftRestart();
    DrvStatus_t st = tof_drv(ret);
    if ((st != DRV_OK) && (on_ground != 0U))
        st = TOF_Reinitialize();

    tof_retry_ms = HAL_GetTick();
    if (tof_fail_count < 0xFFU)
        tof_fail_count++;
    Fault_Report(FAULT_TOF_STALL, (st == DRV_OK) ? DRV_ERR_STALE : st,
                 ((uint32_t)tof_fail_count << 24) | ((uint32_t)ret & 0xFFFFFFU));
    return st;
}

DrvStatus_t TOF_Read(long *distance, uint8_t *valid)
{
    const int32_t ret = CUSTOM_RANGING_SENSOR_GetDistance(CUSTOM_VL53L3CX, &Result);

    if (valid != NULL)
        *valid = 0U;
    if (ret == BSP_ERROR_BUSY)
        return DRV_ERR_BUSY;

    tof_last_event_ms = HAL_GetTick();
    if (ret != BSP_ERROR_NONE)
        return tof_drv(ret);

    const uint8_t ok = TOF_UpdateDistanceFromResult(distance);
    if (valid != NULL)
        *valid = ok;
    return DRV_OK;
}
