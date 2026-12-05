#include "main.h"
#include "rf24.h"
#include "TOF/tof.h"
#include "6_Runtime/scheduler.h"
#include "IMU/accel_offset.h"
#include "IMU/imu.h"
#include "PWM/PWM.h"
#include "5_Supervisor/debug_mode.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/rc_failsafe.h"
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/health.h"
#include "telem_blocks.h"
#include "telem_vars.h"
#include "1_Estimation/sensor_prefilter.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "Receiver/receiver.h"
#include <string.h>
#include <stddef.h>
#include <math.h>
#include "rf24_internal.h"

static uint16_t u32_to_u16_sat(uint32_t v)
{
    return (uint16_t)((v > 65535U) ? 65535U : v);
}

static uint16_t f32_to_u16_sat(float v)
{
    if (!(v > 0.0f))
        return 0U;
    return (uint16_t)((v > 65535.0f) ? 65535.0f : v + 0.5f);
}

static int16_t f32_to_i16(float v, float scale)
{
    float s = v * scale;
    if (s > 32767.0f) { s = 32767.0f; }
    if (s < -32768.0f) { s = -32768.0f; }
    return (int16_t)s;
}

static uint8_t f32_to_u8_weight(float w)
{
    float s = w * TELEM_CF_WEIGHT_SCALE + 0.5f;
    if (s > 255.0f) { s = 255.0f; }
    if (!(s > 0.0f)) { s = 0.0f; }
    return (uint8_t)s;
}

/* ============================================================
 *                    TELEMETRY PACKETS
 * ============================================================ */

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

static uint32_t clamp_u32(uint32_t v, uint32_t hi)
{
    return (v > hi) ? hi : v;
}

static uint16_t build_status_flags(const ControlSystem_t *sys)
{
    return (uint16_t)((AccelOffset_IsValid() ? TELEM_STATUS_ACCEL_OFFSET_VALID : 0U) |
                      (GroundDetector_IsOnGround() ? TELEM_STATUS_ON_GROUND : 0U) |
                      (FlightParams_Received() ? TELEM_STATUS_FLIGHT_TUNING_SET : 0U) |
                      (FilterParams_Received() ? TELEM_STATUS_FILTER_TUNING_SET : 0U) |
                      (Mixer_KFReceived() ? TELEM_STATUS_KF_SET : 0U) |
                      (FilterParams_Get()->accel_in_flight
                           ? TELEM_STATUS_ACCEL_IN_FLIGHT : 0U) |
                      ((sys && (sys->reset_calib.angle_active || sys->reset_calib.rate_active))
                           ? TELEM_STATUS_CALIBRATING : 0U) |
                      (BatteryMonitor_IsLow() ? TELEM_STATUS_VBAT_LOW : 0U) |
                      Scheduler_ResetStatusBits());
}

void TelemPkt_BuildState(Packet1_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_STATE;
    p->sequence = seq;
    p->status_flags = build_status_flags(sys);
    p->ack_code = g_last_pid_code;
    p->ack_seq16 = g_last_pid_seq16;
    p->mode = (uint8_t)FlightMode_Get();
    p->drone_tick_ms = (uint16_t)(HAL_GetTick() & 0xFFFFU);
    p->imu_gap_count = (uint8_t)(Scheduler_GetImuGapCount() & 0xFFU);
    if (sys == NULL)
        return;

    {
        const float mv = sys->sensor.battery * 1000.0f + 0.5f;
        p->battery_mv = (uint16_t)((mv > 65535.0f) ? 65535.0f : ((mv < 0.0f) ? 0.0f : mv));
    }
    p->euler_x = f32_to_i16(sys->state.euler.x, TELEM_SCALE);
    p->euler_y = f32_to_i16(sys->state.euler.y, TELEM_SCALE);
    p->euler_z = f32_to_i16(sys->state.euler.z, TELEM_SCALE);
    p->omega_x = f32_to_i16(sys->state.omega_body.x, TELEM_SCALE);
    p->omega_y = f32_to_i16(sys->state.omega_body.y, TELEM_SCALE);
    p->omega_z = f32_to_i16(sys->state.omega_body.z, TELEM_SCALE);
    p->accel_body_x = f32_to_i16(sys->state.accel_body.x, TELEM_SCALE);
    p->accel_body_y = f32_to_i16(sys->state.accel_body.y, TELEM_SCALE);
    p->accel_body_z = f32_to_i16(sys->state.accel_body.z, TELEM_SCALE);
}

static void build_control(Packet2_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_CONTROL;
    p->sequence = seq;
    p->tof_sample_sequence = tof_sample_sequence;
    if (sys == NULL)
        return;

    p->thrust_sp = f32_to_i16(sys->signals.thrust_sp, TELEM_THRUST_SCALE);
    p->angle_sp_roll = f32_to_i16(sys->signals.angle_sp.roll, TELEM_SCALE);
    p->angle_sp_pitch = f32_to_i16(sys->signals.angle_sp.pitch, TELEM_SCALE);
    p->rate_sp_p = f32_to_i16(sys->signals.rate_sp.p, TELEM_SCALE);
    p->rate_sp_q = f32_to_i16(sys->signals.rate_sp.q, TELEM_SCALE);
    p->rate_sp_r = f32_to_i16(sys->signals.rate_sp.r, TELEM_SCALE);
    p->tau_x = f32_to_i16(sys->signals.torque_pid.tau_x, TELEM_SCALE);
    p->tau_y = f32_to_i16(sys->signals.torque_pid.tau_y, TELEM_SCALE);
    p->tau_z = f32_to_i16(sys->signals.torque_pid.tau_z, TELEM_SCALE);
    p->distance = (int16_t)sys->sensor.distance;
    p->baro_alt = sys->state.baro_altitude;
    p->imu_temp = f32_to_i16(sys->sensor.imu.temp_c, TELEM_TEMP_SCALE);
}

static void build_gps(Packet3_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    p->lat_e7 = g->lat_e7;
    p->lon_e7 = g->lon_e7;
    p->hmsl_mm = g->hmsl_mm;
    p->vel_n_mm_s = (int16_t)clamp_i32(g->vel_n_mm_s, -32768, 32767);
    p->vel_e_mm_s = (int16_t)clamp_i32(g->vel_e_mm_s, -32768, 32767);
    p->vel_d_mm_s = (int16_t)clamp_i32(g->vel_d_mm_s, -32768, 32767);
    p->h_acc_cm = (uint16_t)clamp_u32((g->h_acc_mm + 5U) / 10U, 65535U);
    p->v_acc_cm = (uint16_t)clamp_u32((g->v_acc_mm + 5U) / 10U, 65535U);
    p->s_acc_mm_s = (uint16_t)clamp_u32(g->s_acc_mm_s, 65535U);
    p->pdop_x100 = g->pdop_x100;
    p->num_sv = g->num_sv;
    p->fix = (uint8_t)((g->fix_type & TELEM_GPS_FIX_TYPE_MASK) |
                       (g->fix_ok ? TELEM_GPS_FIX_OK : 0U) |
                       (g->llh_valid ? TELEM_GPS_LLH_VALID : 0U));
    p->update_count = (uint8_t)(g->update_count & 0xFFU);
}

static uint16_t cov_to_sigma_milli(float var)
{
    if (!(var >= 0.0f))
        return TELEM_GPSD_SIGMA_INVALID;
    const float s = sqrtf(var) * 1000.0f + 0.5f;
    return (s >= 65534.0f) ? 65534U : (uint16_t)s;
}

static void build_gps_debug(Packet7_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS_DEBUG;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    const GPS_Stats_t *st = GPS_GetStats();
    const uint32_t now = HAL_GetTick();

    p->itow_ms = g->itow_ms;
    p->pvt_age_ms = (g->update_count == 0U) ? 65535U
                    : (uint16_t)clamp_u32(now - g->rx_tick, 65535U);

    uint8_t flags = 0U;
    if ((g->cov_update_count != 0U) && (g->pos_cov_valid != 0U))
    {
        flags |= TELEM_GPSD_POS_COV_VALID;
        p->pos_sig_n_mm = cov_to_sigma_milli(g->pos_cov[0]);
        p->pos_sig_e_mm = cov_to_sigma_milli(g->pos_cov[3]);
        p->pos_sig_d_mm = cov_to_sigma_milli(g->pos_cov[5]);
        const float den = g->pos_cov[0] * g->pos_cov[3];
        float r = (den > 0.0f) ? (g->pos_cov[1] / sqrtf(den)) * 100.0f : 0.0f;
        r = (r > 100.0f) ? 100.0f : ((r < -100.0f) ? -100.0f : r);
        p->pos_corr_ne = (int8_t)lroundf(r);
    }
    else
    {
        p->pos_sig_n_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_sig_e_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_sig_d_mm = TELEM_GPSD_SIGMA_INVALID;
        p->pos_corr_ne = 0;
    }
    if ((g->cov_update_count != 0U) && (g->vel_cov_valid != 0U))
    {
        flags |= TELEM_GPSD_VEL_COV_VALID;
        p->vel_sig_n_mm_s = cov_to_sigma_milli(g->vel_cov[0]);
        p->vel_sig_e_mm_s = cov_to_sigma_milli(g->vel_cov[3]);
        p->vel_sig_d_mm_s = cov_to_sigma_milli(g->vel_cov[5]);
    }
    else
    {
        p->vel_sig_n_mm_s = TELEM_GPSD_SIGMA_INVALID;
        p->vel_sig_e_mm_s = TELEM_GPSD_SIGMA_INVALID;
        p->vel_sig_d_mm_s = TELEM_GPSD_SIGMA_INVALID;
    }
    if ((g->cov_update_count != 0U) && (g->cov_itow_ms == g->itow_ms))
        flags |= TELEM_GPSD_COV_SAME_EPOCH;
    flags |= (uint8_t)(((uint8_t)st->cov_cfg << TELEM_GPSD_COV_CFG_SHIFT) & TELEM_GPSD_COV_CFG_MASK);
    p->cov_flags = flags;

    p->ubx_ck_errors = (uint16_t)(st->ubx_ck_errors & 0xFFFFU);
    p->uart_errors = (uint16_t)(st->uart_errors & 0xFFFFU);
    p->rx_overflow = (uint16_t)(st->rx_overflow & 0xFFFFU);
    p->rx_age_ms = (st->rx_bytes == 0U) ? 255U : (uint8_t)clamp_u32(now - st->last_rx_tick, 255U);
    const uint8_t baud_code = (st->found_baud == GPS_DEFAULT_BAUD) ? 0U
                            : (st->found_baud == GPS_TARGET_BAUD)  ? 1U
                            : (st->found_baud == GPS_LEGACY_BAUD)  ? 2U : 3U;
    p->init_info = (uint8_t)(((uint8_t)st->init_result & TELEM_GPSD_INIT_RESULT_MASK) |
                             ((uint8_t)(baud_code << TELEM_GPSD_INIT_BAUD_SHIFT) & TELEM_GPSD_INIT_BAUD_MASK));
    p->nak_count = (uint8_t)(st->nak_count & 0xFFU);
}

static int16_t cov_to_rho(float cov_ij, float var_i, float var_j)
{
    const float den = var_i * var_j;
    if (!(den > 0.0f) || !(cov_ij == cov_ij))
        return 0;
    float r = cov_ij / sqrtf(den);
    r = (r > 1.0f) ? 1.0f : ((r < -1.0f) ? -1.0f : r);
    return (int16_t)lroundf(r * TELEM_GPSCOV_RHO_SCALE);
}

static void pack_cov3(const float c[6], uint16_t sig[3], int16_t rho[3])
{
    sig[0] = cov_to_sigma_milli(c[0]);
    sig[1] = cov_to_sigma_milli(c[3]);
    sig[2] = cov_to_sigma_milli(c[5]);
    rho[0] = cov_to_rho(c[1], c[0], c[3]);
    rho[1] = cov_to_rho(c[2], c[0], c[5]);
    rho[2] = cov_to_rho(c[4], c[3], c[5]);
}

static void build_gps_cov(Packet8_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_GPS_COV;
    p->sequence = seq;
    p->pos_sig_n_mm = p->pos_sig_e_mm = p->pos_sig_d_mm = TELEM_GPSD_SIGMA_INVALID;
    p->vel_sig_n_mm_s = p->vel_sig_e_mm_s = p->vel_sig_d_mm_s = TELEM_GPSD_SIGMA_INVALID;
    if (sys == NULL)
        return;

    const GPS_Data_t *g = &sys->sensor.gps;
    if (g->cov_update_count == 0U)
        return;

    uint16_t sig[3];
    int16_t rho[3];
    uint8_t flags = 0U;
    p->cov_itow_ms = g->cov_itow_ms;

    if (g->pos_cov_valid != 0U)
    {
        flags |= TELEM_GPSD_POS_COV_VALID;
        pack_cov3(g->pos_cov, sig, rho);
        p->pos_sig_n_mm = sig[0];
        p->pos_sig_e_mm = sig[1];
        p->pos_sig_d_mm = sig[2];
        p->pos_rho_ne = rho[0];
        p->pos_rho_nd = rho[1];
        p->pos_rho_ed = rho[2];
    }
    if (g->vel_cov_valid != 0U)
    {
        flags |= TELEM_GPSD_VEL_COV_VALID;
        pack_cov3(g->vel_cov, sig, rho);
        p->vel_sig_n_mm_s = sig[0];
        p->vel_sig_e_mm_s = sig[1];
        p->vel_sig_d_mm_s = sig[2];
        p->vel_rho_ne = rho[0];
        p->vel_rho_nd = rho[1];
        p->vel_rho_ed = rho[2];
    }
    if (g->cov_itow_ms == g->itow_ms)
        flags |= TELEM_GPSD_COV_SAME_EPOCH;
    p->cov_flags = flags;
}

static void build_debug(Packet4_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_DEBUG;
    p->sequence = seq;
    if (sys == NULL)
        return;

    p->mag_x = f32_to_i16(sys->state.mag.x, TELEM_MAG_SCALE);
    p->mag_y = f32_to_i16(sys->state.mag.y, TELEM_MAG_SCALE);
    p->mag_z = f32_to_i16(sys->state.mag.z, TELEM_MAG_SCALE);
    p->cf_bias_phi = f32_to_i16(sys->estimator.phi.bias, TELEM_CF_BIAS_SCALE);
    p->cf_bias_theta = f32_to_i16(sys->estimator.theta.bias, TELEM_CF_BIAS_SCALE);
    p->cf_weight_phi = f32_to_u8_weight(sys->estimator.phi.accel_weight);
    p->cf_weight_theta = f32_to_u8_weight(sys->estimator.theta.accel_weight);

    const AltitudeEstimator_t *e = &sys->alt_est;
    const AltSrc_t *as = &sys->alt_src;
    const uint8_t alt_source = (as->src == ALT_SRC_INS) ? TELEM_ALT_SOURCE_INS : (uint8_t)e->source;
    p->alt_h = f32_to_i16(as->h, TELEM_SCALE);
    p->alt_v = f32_to_i16(as->v, TELEM_SCALE);
    p->alt_z_sp = f32_to_i16(sys->signals.position_sp.z, TELEM_SCALE);
    p->alt_vz_sp = f32_to_i16(sys->signals.velocity_sp.vz, TELEM_SCALE);
    p->alt_tof_h = f32_to_i16(e->tof_height, TELEM_SCALE);
    p->alt_accel_bias = f32_to_i16(e->accel_bias, TELEM_SCALE);
    p->alt_flags = (uint8_t)(
        ((sys->alt_hold.engaged != 0U) ? TELEM_ALT_ENGAGED : 0U) |
        ((as->valid != 0U) ? TELEM_ALT_VALID : 0U) |
        ((alt_source << TELEM_ALT_SOURCE_SHIFT) & TELEM_ALT_SOURCE_MASK) |
        ((InsApp_AltWanted() != 0U) ? TELEM_ALT_INS_WANTED : 0U) |
        ((e->tof_rejected != 0U) ? TELEM_ALT_TOF_REJECTED : 0U) |
        (((sys->alt_hold.engaged != 0U) && (sys->alt_hold.blend < 1.0f))
            ? TELEM_ALT_BLENDING : 0U));
    p->throttle_stick = f32_to_u8_weight(sys->signals.throttle_stick);
    p->ctrl_flags = (uint8_t)(((NRF24_IsRateAnglePidReceived() != 0U) ? TELEM_CTRL_PID_RATE_ANGLE_SET : 0U) |
                              ((RcFailsafe_Active() != 0U) ? TELEM_CTRL_RC_FAILSAFE : 0U) |
                              (((RcFailsafe_Source() & RC_FS_SRC_NOFRAME) != 0U) ? TELEM_CTRL_RC_FS_NOFRAME : 0U) |
                              ((RcFailsafe_Descending() != 0U) ? TELEM_CTRL_RC_FS_DESCEND : 0U) |
                              (((Health_Warn() & HLT_ALT) != 0U) ? TELEM_CTRL_HLT_WARN_ALT : 0U) |
                              (((Health_Warn() & HLT_BATT) != 0U) ? TELEM_CTRL_HLT_WARN_BATT : 0U) |
                              (((Health_Warn() & (HLT_IMU | HLT_BARO)) != 0U) ? TELEM_CTRL_HLT_WARN_SENSOR : 0U) |
                              (((Health_Warn() & HLT_EST) != 0U) ? TELEM_CTRL_HLT_WARN_EST : 0U));
    p->alt_reanchor = e->reanchor_count;
    p->alt_stick_center = f32_to_u8_weight(sys->alt_hold.stick_center);
}

static void build_config(Packet5_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    const float rad2deg = 180.0f / (float)M_PI;

    p->id = TELEM_ID_CONFIG;
    p->sequence = seq;
    if (sys != NULL)
    {
        p->euler_offset_x = f32_to_i16(sys->state.euler_offset.x * rad2deg, TELEM_SCALE);
        p->euler_offset_y = f32_to_i16(sys->state.euler_offset.y * rad2deg, TELEM_SCALE);
    }
    {
        const float kf_raw = Mixer_GetKF() * TELEM_KF_SCALE + 0.5f;
        p->kf = (uint16_t)((kf_raw > 65535.0f) ? 65535.0f : ((kf_raw < 0.0f) ? 0.0f : kf_raw));
    }
    PWM_GetMotorMap(p->motor_map);
    p->motor_test = PWM_MotorTest_Status();
    p->motor_test_duty = PWM_MotorTest_DutyX1000();

    {
        SchedulerDiag_t dg;
        Diag_Snapshot(&dg);
        p->imu_overflow = u32_to_u16_sat(imu_queue_stats.overflow);
        p->imu_dropped = u32_to_u16_sat(imu_queue_stats.dropped);
        p->imu_max_depth = (uint8_t)((imu_queue_stats.max_depth > 255U) ? 255U
                                                                         : imu_queue_stats.max_depth);
        imu_queue_stats.max_depth = 0U;
        p->loop_max_task = dg.loop_max_task;
        p->loop_max_us = dg.loop_max_us;
        p->tof_read_max_us = dg.tof_read_max_us;
        p->rf_max_rt = NRF24_MaxRtCount();
        p->gyro_vib = f32_to_u16_sat(dg.gyro_vib_rms * (180.0f / (float)M_PI) * TELEM_VIB_GYRO_SCALE);
        p->accel_vib = f32_to_u16_sat(dg.accel_vib_rms * TELEM_VIB_ACCEL_SCALE);
    }
}

static int32_t m_to_cm_i32(float m)
{
    const float cm = m * 100.0f;
    if (cm > 2.0e9f)  return 2000000000L;
    if (cm < -2.0e9f) return -2000000000L;
    return (int32_t)cm;
}

static int16_t f32_to_i16_sat(float v)
{
    if (!(v == v))
        return 0;
    if (v > 32767.0f)  return 32767;
    if (v < -32767.0f) return -32767;
    return (int16_t)((v >= 0.0f) ? v + 0.5f : v - 0.5f);
}

static void build_status(Packet12_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    const InsAppStatus_t *st = InsApp_Status();
    const RcSwitches_t *sw = Receiver_Switches();
    const uint32_t cyc_us = SystemCoreClock / 1000000U;
    p->id = TELEM_ID_STATUS;
    p->sequence = seq;
    p->ekf_state = st->state;
    p->ekf_flags = st->flags;
    p->ekf_nav = (uint8_t)((st->nav_gps ? 0x01U : 0U) | (st->nav_fallback ? 0x02U : 0U));
    p->ekf_run_id = st->run_id;
    p->ekf_n_nan = u32_to_u16_sat(st->n_nan);
    p->ekf_align_n = u32_to_u16_sat(st->align_n);
    p->ekf_align_ds = ((st->state == INS_ST_ALIGN) && (st->align_n != 0U)) ?
                      u32_to_u16_sat((TelemBlocks_Tick01() - st->t_align0) / 1000U) : 0U;
    p->ekf_n_fallback = u32_to_u16_sat(st->n_fallback);
    p->ekf_cpu_max_us = u32_to_u16_sat(st->cpu_max_cyc / cyc_us);
    p->ekf_cfg_crc = InsApp_CfgCrc();
    p->att_src = sys->att_src.src;
    p->att_n_switch = u32_to_u16_sat(sys->att_src.n_switch);
    p->rc_sw = (uint8_t)((sw->swa & 1U) | ((sw->swb & 1U) << 1) | ((sw->swc & 3U) << 2) | ((sw->swd & 1U) << 4));
    p->arm_mask = ArmCheck_Mask();
    p->health = Health_Get();
    p->gps_ok = sys->gps_nav.gps_ok;
    p->tv_def_crc = TelemVars_DefCrc();
}

static void build_poshold(Packet11_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_POSHOLD;
    p->sequence = seq;
    if (sys == NULL)
        return;
    const PosHold_t *h = &sys->pos_hold;
    p->flags = PosHold_Flags(h);
    p->why = h->why;
    p->err_n_cm = f32_to_i16_sat((h->sp[0] - h->p[0]) * 100.0f);
    p->err_e_cm = f32_to_i16_sat((h->sp[1] - h->p[1]) * 100.0f);
    p->pos_n_cm = m_to_cm_i32(h->p[0]);
    p->pos_e_cm = m_to_cm_i32(h->p[1]);
    p->vel_n_mm_s = f32_to_i16_sat(h->v[0] * 1000.0f);
    p->vel_e_mm_s = f32_to_i16_sat(h->v[1] * 1000.0f);
    p->vsp_n_mm_s = f32_to_i16_sat(h->v_sp[0] * 1000.0f);
    p->vsp_e_mm_s = f32_to_i16_sat(h->v_sp[1] * 1000.0f);
    p->roll_sp_mrad = f32_to_i16_sat(h->roll * 1000.0f);
    p->pitch_sp_mrad = f32_to_i16_sat(h->pitch * 1000.0f);
    p->n_engage = h->n_engage;
    p->n_release = h->n_release;
    p->n_jump = h->n_jump;
}

static void build_nav(Packet6_t *p, const ControlSystem_t *sys, uint16_t seq)
{
    p->id = TELEM_ID_NAV;
    p->sequence = seq;
    if (sys == NULL)
        return;

    const GpsNav_t *n = &sys->gps_nav;
    p->flags = (uint8_t)((n->gps_ok ? TELEM_NAV_GPS_OK : 0U) |
                         (n->home_set ? TELEM_NAV_HOME_SET : 0U));
    p->fail_reasons = n->fail_reasons;
    p->pos_n_cm = m_to_cm_i32(n->pos_n);
    p->pos_e_cm = m_to_cm_i32(n->pos_e);
    p->pos_d_cm = m_to_cm_i32(n->pos_d);

    const GPS_RxConfig_t *rc = GPS_GetConfig();
    const GpsNavConfig_t *nc = GpsNav_GetConfig();
    const GPS_CfgStatus_t st = GPS_GetConfigStatus();
    p->gps_meas_period_ms = rc->meas_period_ms;
    p->gps_gnss_mask = rc->gnss_mask;
    p->gps_dynmodel = rc->dynmodel;
    p->gps_min_elev_deg = rc->min_elev_deg;
    p->gps_min_cno_dbhz = rc->min_cno_dbhz;
    p->nav_min_sv = nc->min_sv;
    p->nav_hacc_on_cm = f32_to_u16_sat(nc->hacc_on_m * 100.0f);
    p->nav_hacc_off_cm = f32_to_u16_sat(nc->hacc_off_m * 100.0f);
    p->nav_sacc_max_cm_s = (uint8_t)((nc->sacc_max_m_s * 100.0f > 255.0f) ? 255U
                                     : (uint8_t)(nc->sacc_max_m_s * 100.0f));
    p->gps_cfg_status = (uint8_t)(((uint8_t)st & TELEM_GPS_CFG_STATUS_MASK) |
                                  ((nc->from_pc != 0U) ? TELEM_GPS_CFG_NAV_FROM_PC : 0U) |
                                  ((st != GPS_CFG_IDLE) ? TELEM_GPS_CFG_RX_FROM_PC : 0U));
    p->gps_cfg_count = GPS_GetConfigCount();
}

static void build_fault(Packet10_t *p, uint16_t seq)
{
    static uint8_t cursor = 0U;

    p->id = TELEM_ID_FAULT;
    p->sequence = seq;
    const uint32_t latched = Fault_Latched();
    p->latched = latched;

    p->arm_block = ArmCheck_Mask();

    uint8_t filled = 0U;
    const uint8_t start = cursor;
    for (uint8_t step = 0U; (step < (uint8_t)FAULT_N) && (filled < TELEM_FAULT_ENTRIES); step++)
    {
        const uint8_t k = (uint8_t)((start + step) % (uint8_t)FAULT_N);
        if (((latched >> k) & 1UL) == 0U)
            continue;
        FaultEntry_t f;
        if (Fault_Snapshot((FaultSrc_t)k, &f) == 0U)
            continue;
        TelemFaultEntry_t *t = &p->e[filled++];
        t->src = k;
        t->code = f.last_code;
        t->count = f.count;
        t->detail = f.last_detail;
        t->last_ms = f.last_ms;
        cursor = (uint8_t)((k + 1U) % (uint8_t)FAULT_N);
    }
    for (; filled < TELEM_FAULT_ENTRIES; filled++)
        p->e[filled].src = TELEM_FAULT_SRC_NONE;
}

void TelemPkt_BuildLegacyFrame(TelemetryFrame96_t *frame, const ControlSystem_t *sys, uint16_t seq)
{
    memset(frame, 0, sizeof(*frame));
    TelemPkt_BuildState(&frame->p1, sys, seq);
    build_control(&frame->p2, sys, seq);

    switch (seq & 0x07U)
    {
    case 0U:
    case 4U:  build_gps(&frame->slot.gps, sys, seq);             break;
    case 3U:  build_gps_debug(&frame->slot.gps_debug, sys, seq); break;
    case 7U:
        if ((seq & 0x08U) != 0U)
            build_status(&frame->slot.status, sys, seq);
        else
            build_gps_cov(&frame->slot.gps_cov, sys, seq);
        break;
    case 2U:  build_debug(&frame->slot.debug, sys, seq);         break;
    case 6U:
        if ((seq & 0x08U) != 0U)
            build_fault(&frame->slot.fault, seq);
        else
            build_config(&frame->slot.config, sys, seq);
        break;
    case 5U:
        if ((seq & 0x08U) != 0U)
            build_poshold(&frame->slot.poshold, sys, seq);
        else
            build_nav(&frame->slot.nav, sys, seq);
        break;
    default:  build_nav(&frame->slot.nav, sys, seq);             break;
    }
}

/* ============================================================
 *                     DEBUG MODE FRAME
 * ============================================================ */
static uint16_t f32_to_u16_scaled(float v, float scale)
{
    return f32_to_u16_sat(v * scale);
}

void TelemPkt_BuildDebugFrame(DebugFrame96_t *frame, const ControlSystem_t *sys, uint16_t seq)
{
    const uint32_t now_ms = HAL_GetTick();
    PacketDbgA_t *a = &frame->a;
    PacketDbgB_t *b = &frame->b;
    PacketDbgC_t *c = &frame->c;

    memset(frame, 0, sizeof(*frame));
    a->id = TELEM_ID_DBG_A;
    b->id = TELEM_ID_DBG_B;
    c->id = TELEM_ID_DBG_C;
    a->sequence = seq;
    b->sequence = seq;
    c->sequence = seq;

    a->drone_tick_ms = (uint16_t)(now_ms & 0xFFFFU);
    a->mode = (uint8_t)FlightMode_Get();
    a->dbg_flags = DebugMode_Flags();
    a->ack_code = g_last_pid_code;
    a->ack_seq16 = g_last_pid_seq16;
    for (uint8_t i = 0U; i < 4U; i++)
    {
        a->duty[i] = f32_to_u16_scaled(DebugMode_Applied(i), TELEM_DBG_DUTY_SCALE);
        c->duty_target[i] = (uint8_t)f32_to_u16_scaled(DebugMode_Target(i), TELEM_DBG_TARGET_SCALE);
    }
    a->hb_age_ms = DebugMode_HeartbeatAgeMs(now_ms);
    a->imu_gap_count = (uint8_t)(Scheduler_GetImuGapCount() & 0xFFU);
    a->cmd_count = DebugMode_CommandCount();
    b->mag_seq = DebugMode_MagSeq();
    b->tof_sample_sequence = tof_sample_sequence;
    b->rf_max_rt = NRF24_MaxRtCount();
    c->status_flags = build_status_flags(sys);
    if (sys == NULL)
        return;

    {
        const float mv = sys->sensor.battery * 1000.0f + 0.5f;
        a->battery_mv = (uint16_t)((mv > 65535.0f) ? 65535.0f : ((mv < 0.0f) ? 0.0f : mv));
    }
    a->baro_pa = sys->sensor.baro.pressure;
    a->baro_temp = f32_to_i16(sys->sensor.baro.temperature, TELEM_TEMP_SCALE);
    a->baro_seq = sys->sensor.baro.seq;

    b->mag_raw[0] = f32_to_i16(sys->sensor.imu.mx, TELEM_MAG_SCALE);
    b->mag_raw[1] = f32_to_i16(sys->sensor.imu.my, TELEM_MAG_SCALE);
    b->mag_raw[2] = f32_to_i16(sys->sensor.imu.mz, TELEM_MAG_SCALE);
    b->accel_raw[0] = f32_to_i16(sys->sensor.imu.ax, TELEM_DBG_ACC_SCALE);
    b->accel_raw[1] = f32_to_i16(sys->sensor.imu.ay, TELEM_DBG_ACC_SCALE);
    b->accel_raw[2] = f32_to_i16(sys->sensor.imu.az, TELEM_DBG_ACC_SCALE);
    b->gyro_raw[0] = f32_to_i16(sys->sensor.imu.gx, TELEM_DBG_GYRO_SCALE);
    b->gyro_raw[1] = f32_to_i16(sys->sensor.imu.gy, TELEM_DBG_GYRO_SCALE);
    b->gyro_raw[2] = f32_to_i16(sys->sensor.imu.gz, TELEM_DBG_GYRO_SCALE);
    b->imu_temp = f32_to_i16(sys->sensor.imu.temp_c, TELEM_TEMP_SCALE);
    b->distance = (int16_t)sys->sensor.distance;

    c->euler[0] = f32_to_i16(sys->state.euler.x, TELEM_SCALE);
    c->euler[1] = f32_to_i16(sys->state.euler.y, TELEM_SCALE);
    c->euler[2] = f32_to_i16(sys->state.euler.z, TELEM_SCALE);
    c->mag_filt[0] = f32_to_i16(sys->state.mag.x, TELEM_MAG_SCALE);
    c->mag_filt[1] = f32_to_i16(sys->state.mag.y, TELEM_MAG_SCALE);
    c->mag_filt[2] = f32_to_i16(sys->state.mag.z, TELEM_MAG_SCALE);
    c->baro_filt = sys->state.baro_altitude;
    c->accel_body[0] = f32_to_i16(sys->state.accel_body.x, TELEM_SCALE);
    c->accel_body[1] = f32_to_i16(sys->state.accel_body.y, TELEM_SCALE);
    c->accel_body[2] = f32_to_i16(sys->state.accel_body.z, TELEM_SCALE);
}
