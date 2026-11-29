/*
 * tof.c
 *
 *  Created on: Feb 13, 2026
 *      Author: trinh
 */
#include "tof.h"
#include "custom_ranging_sensor.h"
#include "vl53lx_api_core.h"
#include <string.h>

long tof_last_distance_mm = 0;
volatile uint16_t tof_sample_sequence = 0U;
volatile uint8_t tof_enabled = 1U;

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

    /* Nhieu muc tieu: lay muc tieu hop le co TIN HIEU MANH NHAT (thuong la mat san)
     * thay vi muc tieu gan nhat - bay cao, vung nhin ~25 do de bat chan ban / mep do
     * vat lam TOF "dung" sai. */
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
        /* Keep last good sample when status is invalid to avoid jitter spikes. */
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

/* Lan cuoi co mot khung do ket thuc (ke ca khung loi). Watchdog dua vao day. */
static uint32_t tof_last_event_ms = 0U;
volatile uint16_t tof_recover_count = 0U;

static VL53L3CX_Object_t *TOF_Obj(void)
{
    return (VL53L3CX_Object_t *)CUSTOM_RANGING_CompObj[CUSTOM_VL53L3CX];
}

int32_t TOF_Init(void) {
    int32_t ret;

    tof_last_event_ms = HAL_GetTick();

    ret = CUSTOM_RANGING_SENSOR_Init(CUSTOM_VL53L3CX);
    if (ret != BSP_ERROR_NONE)
    {
        return ret;
    }
    
    Profile.RangingProfile = RS_MULTI_TARGET_LONG_RANGE;
    Profile.TimingBudget = TIMING_BUDGET;
    Profile.Frequency = (uint32_t) 1000 / TIMING_BUDGET; // Hz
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

/* Khoi dong lai day du (XSHUT + boot + RefSpad): chan CPU hang chuc ms,
 * chi goi khi drone khong bay. */
int32_t TOF_Reinitialize(void)
{
    VL53L3CX_Object_t *obj = TOF_Obj();

    VL53LX_HistDmaAbort();
    if (obj != NULL)
    {
        /* Cam bien co the dang treo: bo qua loi Stop. XSHUT trong Init se reset
         * chip, nen xoa co de VL53L3CX_Init/Start khong tu choi lan goi thu hai. */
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

/* Khoi dong lai nhe: chi Stop + Start ranging (vai lenh ghi I2C, khong cho),
 * an toan khi dang bay. Cau hinh va hieu chuan giu nguyen. */
static int32_t TOF_SoftRestart(void)
{
    VL53L3CX_Object_t *obj = TOF_Obj();

    VL53LX_HistDmaAbort();
    if ((obj == NULL) || (obj->IsInitialized == 0U))
        return BSP_ERROR_NO_INIT;

    if (obj->IsRanging != 0U)
        (void)CUSTOM_RANGING_SENSOR_Stop(CUSTOM_VL53L3CX);
    obj->IsRanging = 0U;   /* Stop loi thi van phai cho phep Start */

    return CUSTOM_RANGING_SENSOR_Start(CUSTOM_VL53L3CX, RS_MODE_ASYNC_CONTINUOUS);
}

uint8_t TOF_Watchdog(uint32_t now_ms, uint8_t allow_full_reinit)
{
    int32_t ret;

    if (tof_enabled == 0U)
    {
        /* Khi tat ToF, ngat bi bo qua -> cam bien dung cho clear interrupt.
         * Dat lai moc de bat lai thi watchdog moi khoi dong lai sau timeout. */
        tof_last_event_ms = now_ms;
        return 0U;
    }

    if ((now_ms - tof_last_event_ms) < TOF_STALL_TIMEOUT_MS)
        return 0U;

    tof_last_event_ms = now_ms;   /* gioi han tan suat thu lai */
    tof_recover_count++;

    ret = TOF_SoftRestart();
    if ((ret != BSP_ERROR_NONE) && (allow_full_reinit != 0U))
        ret = TOF_Reinitialize();

    tof_last_event_ms = HAL_GetTick();
    return (ret == BSP_ERROR_NONE) ? 1U : 0U;
}

uint8_t TOF_distance(long *distance)
{
    int32_t ret = CUSTOM_RANGING_SENSOR_GetDistance(CUSTOM_VL53L3CX, &Result);

    if (ret == BSP_ERROR_BUSY)
    {
        return TOF_PENDING;
    }

    tof_last_event_ms = HAL_GetTick();
    if (ret == BSP_ERROR_NONE)
    {
        return TOF_UpdateDistanceFromResult(distance);
    }
    return 0U;
}
