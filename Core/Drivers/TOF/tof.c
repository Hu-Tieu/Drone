#include "tof.h"
#include "custom_ranging_sensor.h"
#include "vl53lx_api_core.h"
#include "vl53lx_api.h"
#include "vl53lx_platform.h"
#include "6_Runtime/runtime_diag.h"
#include "6_Runtime/scheduler.h"
#include "fmpi2c.h"
#include "5_Supervisor/fault_report.h"
#include <string.h>

extern volatile uint16_t vl53lx_tx_dma_err_count;

long tof_last_distance_mm = 0;
volatile uint16_t tof_sample_sequence = 0U;

RANGING_SENSOR_ProfileConfig_t Profile;
RANGING_SENSOR_Result_t Result;
static TofQuality_t tof_quality = { 0U, 0U, 0U, TOF_STATUS_NO_TARGET, 0U };

_Static_assert(sizeof(RANGING_SENSOR_Result_t) == sizeof(VL53L3CX_Result_t), "ToF result layout");

static uint16_t tof_u16(float v, float scale)
{
    const float x = v * scale;
    if (!(x > 0.0f))
        return 0U;
    return (x >= 65535.0f) ? 65535U : (uint16_t)(x + 0.5f);
}

static void tof_set_quality(int8_t j, uint8_t num_targets)
{
    tof_quality.n_targets = num_targets;
    if (j < 0)
    {
        tof_quality.sigma_x10 = 0U;
        tof_quality.signal_x10 = 0U;
        tof_quality.ambient_x100 = 0U;
        tof_quality.status = TOF_STATUS_NO_TARGET;
        return;
    }
    tof_quality.sigma_x10 = tof_u16(Result.ZoneResult[0].Sigma[j], 10.0f);
    tof_quality.signal_x10 = tof_u16(Result.ZoneResult[0].Signal[j], 10.0f);
    tof_quality.ambient_x100 = tof_u16(Result.ZoneResult[0].Ambient[j], 100.0f);
    const uint32_t st = Result.ZoneResult[0].Status[j];
    tof_quality.status = (st > 254U) ? 254U : (uint8_t)st;
}

static uint8_t tof_target_ok(uint8_t j, uint32_t dist)
{
    const float d_m = (float)dist * 1e-3f;
    if (!(Result.ZoneResult[0].Sigma[j] <= TOF_GATE_SIG_MM + TOF_GATE_SIG_REL * (float)dist))
        return 0U;
    return (uint8_t)(Result.ZoneResult[0].Signal[j] * d_m * d_m >= TOF_GATE_SIGNAL_D2);
}

void TOF_GetQuality(TofQuality_t *q)
{
    if (q != NULL)
        *q = tof_quality;
}

static uint8_t TOF_UpdateDistanceFromResult(long *distance)
{
    uint8_t j;
    uint8_t num_targets = (uint8_t)Result.ZoneResult[0].NumberOfTargets;
    int8_t best = -1;
    float best_signal = -1.0f;
    int8_t any = -1;
    float any_signal = -1.0f;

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

        if ((any < 0) || (Result.ZoneResult[0].Signal[j] > any_signal)) {
            any = (int8_t)j;
            any_signal = Result.ZoneResult[0].Signal[j];
        }

        if (((status == 0U) || (status == 6U) || (status == 11U)) && tof_target_ok(j, dist)) {
            const float signal = Result.ZoneResult[0].Signal[j];
            if ((best < 0) || (signal > best_signal)) {
                best = (int8_t)j;
                best_signal = signal;
            }
        }
    }

    if (best < 0) {
        tof_set_quality(any, num_targets);
        return 0U;
    }
    tof_set_quality(best, num_targets);

    tof_last_distance_mm = (long)Result.ZoneResult[0].Distance[best];
    if (distance != NULL)
    {
        *distance = tof_last_distance_mm;
    }
    return 1U;
}

static uint32_t tof_last_event_ms = 0U;
static uint32_t tof_retry_ms = 0U;

/* ==== READ RATE STATE ==== */
static uint8_t tof_enabled = 1U;
static uint8_t tof_mode = TOF_MODE_FAST;
static uint8_t tof_held = 0U;
static uint8_t tof_drop_next = 0U;
static uint8_t tof_fresh_wait = 0U;
static uint32_t tof_valid_ms = 0U;
static uint32_t tof_probe_ms = 0U;

static void tof_rate_reset(uint32_t now_ms)
{
    tof_mode = TOF_MODE_FAST;
    tof_held = 0U;
    tof_drop_next = 0U;
    tof_fresh_wait = 0U;
    tof_valid_ms = now_ms;
    tof_probe_ms = now_ms;
}

static uint8_t tof_read_allowed(void)
{
    if (tof_enabled == 0U)
        return 0U;
    if (tof_mode == TOF_MODE_FAST)
        return 1U;
    return (uint8_t)((tof_drop_next != 0U) || (tof_fresh_wait != 0U));
}

static void tof_rate_update(uint8_t ok, uint32_t now_ms)
{
    tof_fresh_wait = 0U;
    if (ok != 0U)
    {
        tof_mode = TOF_MODE_FAST;
        tof_valid_ms = now_ms;
    }
    else if ((tof_mode == TOF_MODE_FAST) && ((now_ms - tof_valid_ms) >= TOF_SLOW_AFTER_MS))
    {
        tof_mode = TOF_MODE_SLOW;
        tof_probe_ms = now_ms;
    }
}

void TOF_SetEnabled(uint8_t on)
{
    tof_enabled = (uint8_t)(on != 0U);
    if (tof_enabled != 0U)
    {
        tof_mode = TOF_MODE_FAST;
        tof_valid_ms = HAL_GetTick();
    }
}

uint8_t TOF_Mode(void)
{
    return (tof_enabled == 0U) ? TOF_MODE_OFF : tof_mode;
}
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
    tof_rate_reset(tof_last_event_ms);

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

/* ============================================================
 *                 SOFT RESTART (ONE STEP PER CALL)
 * ============================================================ */
typedef enum {
    TOF_RS_IDLE = 0,
    TOF_RS_STOP,
    TOF_RS_LOAD,
    TOF_RS_ARM,
    TOF_RS_VERIFY,
    TOF_RS_N
} TofRestartStep_t;

static TofRestartStep_t tof_rs_step = TOF_RS_IDLE;
static uint16_t tof_rs_dma_err = 0U;
uint16_t tof_rs_step_max_us[TOF_RS_N];

static int32_t tof_rs_run(TofRestartStep_t step)
{
    VL53L3CX_Object_t *obj = TOF_Obj();

    switch (step)
    {
    case TOF_RS_STOP:
        VL53LX_HistDmaAbort();
        if ((obj == NULL) || (obj->IsInitialized == 0U))
            return BSP_ERROR_NO_INIT;
        tof_rs_dma_err = vl53lx_tx_dma_err_count;
        tof_rate_reset(HAL_GetTick());
        if (obj->IsRanging != 0U)
            (void)VL53LX_StopMeasurement(obj);
        obj->IsRanging = 0U;
        return BSP_ERROR_NONE;

    case TOF_RS_LOAD:
        return (VL53LX_StartMeasurement(obj) == VL53LX_ERROR_NONE) ? BSP_ERROR_NONE : BSP_ERROR_COMPONENT_FAILURE;

    case TOF_RS_ARM:
        if (VL53LX_ClearInterruptAndStartMeasurement(obj) != VL53LX_ERROR_NONE)
            return BSP_ERROR_COMPONENT_FAILURE;
        obj->IsRanging = 1U;
        obj->IsContinuous = 1U;
        obj->IsBlocking = 0U;
        return BSP_ERROR_NONE;

    case TOF_RS_VERIFY:
        if (VL53LX_TxDmaActive() != 0U)
            return BSP_ERROR_BUSY;
        return (vl53lx_tx_dma_err_count == tof_rs_dma_err) ? BSP_ERROR_NONE : BSP_ERROR_BUS_ACKNOWLEDGE_FAILURE;

    default:
        return BSP_ERROR_WRONG_PARAM;
    }
}

static uint8_t tof_probe(void)
{
    return (uint8_t)(HAL_FMPI2C_IsDeviceReady(&hfmpi2c1, VL53L3CX_DEVICE_ADDRESS, 1U, 1U) == HAL_OK);
}

static DrvStatus_t tof_rs_service(uint8_t on_ground)
{
    const TofRestartStep_t step = tof_rs_step;
    const uint32_t c0 = Diag_Cycles();
    const int32_t ret = tof_rs_run(step);
    const uint32_t us = (DWT->CYCCNT - c0) / (SystemCoreClock / 1000000U);
    if (us > tof_rs_step_max_us[step])
        tof_rs_step_max_us[step] = (uint16_t)((us > 0xFFFFU) ? 0xFFFFU : us);

    if ((ret == BSP_ERROR_BUSY) && (step == TOF_RS_VERIFY))
        return DRV_ERR_BUSY;
    if ((ret == BSP_ERROR_NONE) && (step != TOF_RS_VERIFY))
    {
        tof_rs_step = (TofRestartStep_t)(step + 1);
        return DRV_ERR_BUSY;
    }

    tof_rs_step = TOF_RS_IDLE;
    DrvStatus_t st = tof_drv(ret);
    if (st != DRV_OK)
    {
        VL53L3CX_Object_t *obj = TOF_Obj();
        if (obj != NULL)
            obj->IsRanging = 0U;
        if ((ret == BSP_ERROR_NO_INIT) && (on_ground != 0U) && (tof_probe() != 0U))
            st = TOF_Reinitialize();
    }
    if (st == DRV_OK)
        Scheduler_SetFlagFromISR(FLAG_VL53CX_IRQ);
    Fault_Report(FAULT_TOF_STALL, (st == DRV_OK) ? DRV_ERR_STALE : st,
                 ((uint32_t)tof_fail_count << 24) | ((uint32_t)step << 20) | ((uint32_t)ret & 0xFFFFFU));
    return st;
}

DrvStatus_t TOF_Watchdog(uint32_t now_ms, uint8_t on_ground)
{
    if (tof_rs_step != TOF_RS_IDLE)
        return tof_rs_service(on_ground);

    if ((tof_held != 0U) || (tof_enabled == 0U))
    {
        tof_last_event_ms = now_ms;
        tof_fail_count = 0U;
        if ((tof_held != 0U) && (tof_enabled != 0U) &&
            ((tof_mode == TOF_MODE_FAST) || ((now_ms - tof_probe_ms) >= TOF_SLOW_PERIOD_MS)))
        {
            tof_drop_next = 1U;
            tof_probe_ms = now_ms;
            Scheduler_SetFlagFromISR(FLAG_VL53CX_IRQ);
        }
        return DRV_OK;
    }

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

    tof_retry_ms = now_ms;
    if (tof_fail_count < 0xFFU)
        tof_fail_count++;
    tof_rs_step = TOF_RS_STOP;
    return tof_rs_service(on_ground);
}

DrvStatus_t TOF_Read(long *distance, uint8_t *valid)
{
    if (valid != NULL)
        *valid = 0U;
    if ((tof_rs_step != TOF_RS_IDLE) && (tof_rs_step != TOF_RS_VERIFY))
        return DRV_ERR_BUSY;

    const uint32_t now_ms = HAL_GetTick();
    if (tof_read_allowed() == 0U)
    {
        tof_held = 1U;
        tof_last_event_ms = now_ms;
        return DRV_ERR_BUSY;
    }

    const int32_t ret = CUSTOM_RANGING_SENSOR_GetDistance(CUSTOM_VL53L3CX, &Result);
    if (ret == BSP_ERROR_BUSY)
        return DRV_ERR_BUSY;

    tof_held = 0U;
    tof_last_event_ms = now_ms;
    if (ret != BSP_ERROR_NONE)
        return tof_drv(ret);

    if (tof_drop_next != 0U)
    {
        tof_drop_next = 0U;
        tof_fresh_wait = 1U;
        return DRV_ERR_BUSY;
    }

    const uint8_t ok = TOF_UpdateDistanceFromResult(distance);
    tof_rate_update(ok, now_ms);
    if (valid != NULL)
        *valid = ok;
    return DRV_OK;
}
