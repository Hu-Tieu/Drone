/* ============================================================
 *      health.c - suc khoe chuc nang + canh bao khi bay
 * ============================================================ */
#include "5_Supervisor/health.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/battery_monitor.h"
#include "5_Supervisor/ground_detector.h"
#include "5_Supervisor/rc_failsafe.h"
#include "IMU/imu.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "flight_system.h"

/* ============================================================
 *                           STATE
 * ============================================================ */
static uint8_t  health = 0U;
static uint8_t  warn = 0U;
static uint16_t baro_seq = 0U;
static uint32_t baro_ms = 0U;
static uint32_t bad_since[8];

/* ============================================================
 *                     HEALTH (TRANG THAI)
 * ============================================================ */
static uint8_t health_compute(const ControlSystem_t *sys, uint32_t now_ms)
{
    uint8_t h = 0U;

    if (IMU_MsSinceLastSample() < HLT_IMU_MAX_AGE_MS)
        h |= HLT_IMU;

    if (sys->sensor.baro.seq != baro_seq)
    {
        baro_seq = sys->sensor.baro.seq;
        baro_ms = now_ms;
    }
    if ((baro_ms != 0U) && ((now_ms - baro_ms) <= HLT_BARO_MAX_AGE_MS))
        h |= HLT_BARO;

    const AltitudeEstimator_t *e = &sys->alt_est;
    if ((e->tof_last_ms != 0U) && ((now_ms - e->tof_last_ms) <= HLT_TOF_MAX_AGE_MS))
        h |= HLT_TOF;
    if (sys->alt_src.valid != 0U)
        h |= HLT_ALT;

    if ((InsApp_Status()->state == INS_ST_RUN) && (sys->att_src.has_ins != 0U) &&
        (sys->att_src.run_id == InsApp_Status()->run_id))
        h |= HLT_EST;

    if (sys->gps_nav.gps_ok != 0U)
        h |= HLT_GPS;

    if (RcFailsafe_Active() == 0U)
        h |= HLT_RC;

    if ((BatteryMonitor_IsLow() == 0U) && ((Fault_Latched() & (1UL << FAULT_ADC)) == 0U))
        h |= HLT_BATT;

    return h;
}

/* ============================================================
 *               CHUC NANG CAN CHO MODE HIEN TAI
 * ============================================================ */
static uint8_t est_wanted(void)
{
    const InsAppStatus_t *st = InsApp_Status();
    if ((st->flags & INS_FLAG_ENABLE) == 0U)
        return 0U;
    return (uint8_t)(((st->flags & INS_FLAG_CF_ONLY) == 0U) || (InsApp_AltWanted() != 0U));
}

static uint8_t health_required(void)
{
    const SystemMode_t m = FlightMode_Get();
    uint8_t est = (est_wanted() != 0U) ? HLT_EST : 0U;
    if ((est != 0U) && (InsApp_NavGps() != 0U))
        est |= HLT_GPS;
    if (m == SYSTEM_MODE_IDLE)
        return (uint8_t)(HLT_WARN_IDLE | est);
    if (m != SYSTEM_MODE_FLIGHT)
        return 0U;
    if (GroundDetector_IsOnGround() != 0U)
        return (uint8_t)((HLT_WARN_FLIGHT & (uint8_t)~HLT_ALT) | est);
    return (uint8_t)(HLT_WARN_FLIGHT | est);
}

/* ============================================================
 *                          UPDATE
 * ============================================================ */
void Health_Update(const ControlSystem_t *sys, uint32_t now_ms)
{
    health = health_compute(sys, now_ms);

    const uint8_t req = health_required();
    uint8_t w = 0U;
    for (uint8_t k = 0U; k < 8U; k++)
    {
        const uint8_t bit = (uint8_t)(1U << k);
        if (((req & bit) == 0U) || ((health & bit) != 0U))
        {
            bad_since[k] = 0U;
            continue;
        }
        if (bad_since[k] == 0U)
            bad_since[k] = now_ms;
        const uint32_t deb = (bit == HLT_BATT) ? HLT_BATT_DEBOUNCE_MS : HLT_DEBOUNCE_MS;
        if ((now_ms - bad_since[k]) >= deb)
            w |= bit;
    }

    const uint8_t fresh = (uint8_t)(w & (uint8_t)~warn);
    if (fresh != 0U)
        Fault_Report(FAULT_HEALTH, DRV_ERR_STALE,
                     ((uint32_t)FlightMode_Get() << 16) | ((uint32_t)fresh << 8) | health);
    warn = w;
}

/* ============================================================
 *                          QUERY
 * ============================================================ */
uint8_t Health_Get(void)
{
    return health;
}

uint8_t Health_Warn(void)
{
    return warn;
}
