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

uint8_t g_last_pid_code = 0;
uint16_t g_last_pid_seq16 = 0;
static uint8_t g_rate_angle_pid_received = 0U;

uint8_t NRF24_IsRateAnglePidReceived(void)
{
    return g_rate_angle_pid_received;
}

/* ============================================================
 *                       PC COMMANDS
 * ============================================================ */

static void applyPid3(PID_t *x, PID_t *y, PID_t *z, const int16_t gains[3][3])
{
    x->kp = (float)gains[0][0] / PID_RX_SCALE;
    x->ki = (float)gains[0][1] / PID_RX_SCALE;
    x->kd = (float)gains[0][2] / PID_RX_SCALE;

    y->kp = (float)gains[1][0] / PID_RX_SCALE;
    y->ki = (float)gains[1][1] / PID_RX_SCALE;
    y->kd = (float)gains[1][2] / PID_RX_SCALE;

    z->kp = (float)gains[2][0] / PID_RX_SCALE;
    z->ki = (float)gains[2][1] / PID_RX_SCALE;
    z->kd = (float)gains[2][2] / PID_RX_SCALE;
}

bool NRF24_ApplyRxCommand(ControlSystem_t *sys, const uint8_t *payload, uint16_t length)
{
    if ((sys == NULL) || (payload == NULL) || (length < 2))
    {
        return false;
    }

    uint16_t id = (uint16_t)payload[0] | ((uint16_t)payload[1] << 8);

    if ((id == RX_RESET_SENSORS_ID) && (length == sizeof(RxResetSensors_t)))
    {
        RxResetSensors_t pkt;
        memcpy(&pkt, payload, sizeof(pkt));
        if (pkt.id != RX_RESET_SENSORS_ID)
        {
            return false;
        }

        if (pkt.values[0] == (int16_t)RX_ACCEL_OFFSET_MAGIC)
        {
            float offset[3];
            for (uint8_t axis = 0U; axis < 3U; axis++)
            {
                offset[axis] = (float)pkt.values[1U + axis] / ACCEL_OFFSET_RX_SCALE;
            }
            const float deg2rad = (float)M_PI / 180.0f;
            Calibration_ApplyAccelOffset(
                sys, offset,
                (float)pkt.values[4] / ACCEL_TRIM_RX_SCALE * deg2rad,
                (float)pkt.values[5] / ACCEL_TRIM_RX_SCALE * deg2rad,
                (uint8_t)((((uint16_t)pkt.values[6]) & RX_ACCEL_FLAG_CAPTURE_TRIM) != 0U));
            AccelOffset_MarkValid();
            g_last_pid_code = 6U;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_FLIGHT_TUNING_MAGIC)
        {
            FlightTuning_t tuning;
            tuning.pid_enable_ratio    = (float)pkt.values[1] / 1000.0f;
            tuning.landed_ratio        = (float)pkt.values[2] / 1000.0f;
            tuning.ground_return_ratio = (float)pkt.values[3] / 1000.0f;
            tuning.airborne_confirm_ms = (uint16_t)((pkt.values[4] > 0) ? pkt.values[4] : 0);
            tuning.tilt_comp_max       = (float)pkt.values[5] / 1000.0f;
            tuning.max_tilt_rad        = (float)pkt.values[6] / 100.0f * (float)M_PI / 180.0f;
            (void)FlightParams_Set(&tuning);
            g_last_pid_code = 7U;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_FILTER_TUNING_MAGIC)
        {
            FilterTuning_t tuning = *FilterParams_Get();
            if ((uint16_t)pkt.values[6] == FILTER_EXT_MARKER)
            {
                const float deg = (float)M_PI / 180.0f;
                const uint16_t ext_flags = (uint16_t)pkt.values[15];
                tuning.norm_sigma_m_s2     = (float)pkt.values[7] / 1000.0f;
                tuning.rate_sigma_rad_s    = (float)pkt.values[8] / 10.0f * deg;
                tuning.angle_sigma_rad     = (float)pkt.values[9] / 100.0f * deg;
                tuning.flight_thrust_ratio = (float)pkt.values[10] / 1000.0f;
                tuning.settle_alpha        = (float)pkt.values[11] / 10000.0f;
                tuning.settle_done_err_rad = (float)pkt.values[12] / 100.0f * deg;
                tuning.settle_done_ticks   = (uint16_t)(((uint32_t)(uint16_t)pkt.values[13] *
                                                         ACCEL_UPDATE_HZ) / 1000U);
                tuning.settle_max_ticks    = (uint16_t)(((uint32_t)(uint16_t)pkt.values[14] *
                                                         ACCEL_UPDATE_HZ) / 1000U);
                tuning.bias_enable          = ((ext_flags & FILTER_EXT_FLAG_BIAS_ENABLE) != 0U) ? 1U : 0U;
                tuning.bias_learn_in_flight = ((ext_flags & FILTER_EXT_FLAG_BIAS_IN_FLIGHT) != 0U) ? 1U : 0U;
                tuning.thrust_az_comp       = ((ext_flags & FILTER_EXT_FLAG_THRUST_AZ_COMP) != 0U) ? 1U : 0U;
                tuning.temp_comp            = ((ext_flags & FILTER_EXT_FLAG_TEMP_COMP) != 0U) ? 1U : 0U;
                tuning.bias_ki_gain        = (float)pkt.values[16] / 1000.0f;
                tuning.angle_deadband_rad  = (float)pkt.values[17] / 100.0f * deg;
            }
            tuning.gyro_cutoff_hz  = (float)pkt.values[1] / FILTER_CUTOFF_RX_SCALE;
            tuning.accel_cutoff_hz = (float)pkt.values[2] / FILTER_CUTOFF_RX_SCALE;
            tuning.cf_alpha_ground = 1.0f - (float)(uint16_t)pkt.values[3] / FILTER_ALPHA_RX_SCALE;
            tuning.cf_alpha_flight = 1.0f - (float)(uint16_t)pkt.values[4] / FILTER_ALPHA_RX_SCALE;
            tuning.accel_in_flight =
                ((((uint16_t)pkt.values[5]) & FILTER_FLAG_ACCEL_IN_FLIGHT) != 0U) ? 1U : 0U;
            (void)FilterParams_Set(sys, &tuning);
            g_last_pid_code = FILTER_TUNING_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_KF_MAGIC)
        {
            const uint32_t bits = (uint32_t)(uint16_t)pkt.values[1] |
                                  ((uint32_t)(uint16_t)pkt.values[2] << 16);
            float kf;
            memcpy(&kf, &bits, sizeof(kf));
            if (!Mixer_SetKF(kf))
            {
                return false;
            }
            g_last_pid_code = KF_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_TORQUE_FF_MAGIC)
        {
            if (!Command_SetTorqueFF((float)pkt.values[1] / TORQUE_FF_RX_SCALE,
                                        (float)pkt.values[2] / TORQUE_FF_RX_SCALE))
            {
                return false;
            }
            g_last_pid_code = TORQUE_FF_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_GPS_CONFIG_MAGIC)
        {
            const uint16_t flags = (uint16_t)pkt.values[10];
            const uint8_t want_rx = (uint8_t)((flags & GPS_CFG_FLAG_RECEIVER) != 0U);
            GpsNavConfig_t nc;
            GPS_RxConfig_t rc;
            nc.min_sv       = (uint8_t)(((pkt.values[6] >= 0) && (pkt.values[6] <= 255)) ? pkt.values[6] : 0);
            nc.hacc_on_m    = (float)pkt.values[7] / 100.0f;
            nc.hacc_off_m   = (float)pkt.values[8] / 100.0f;
            nc.sacc_max_m_s = (float)pkt.values[9] / 100.0f;
            nc.from_pc      = 1U;
            rc.meas_period_ms = (uint16_t)((pkt.values[1] > 0) ? pkt.values[1] : 0);
            rc.gnss_mask      = (uint8_t)(((uint16_t)pkt.values[2] <= 0xFFU) ? pkt.values[2] : 0xFF);
            rc.dynmodel       = (uint8_t)(((pkt.values[3] >= 0) && (pkt.values[3] <= 255)) ? pkt.values[3] : 255);
            rc.min_elev_deg   = (int8_t)(((pkt.values[4] >= -90) && (pkt.values[4] <= 90)) ? pkt.values[4] : 127);
            rc.min_cno_dbhz   = (uint8_t)(((pkt.values[5] >= 0) && (pkt.values[5] <= 255)) ? pkt.values[5] : 255);

            if ((want_rx != 0U) && (FlightMode_Get() != SYSTEM_MODE_SAFETY))
            {
                g_last_pid_code = GPS_CONFIG_REJECT_ACK_CODE;
                g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
                return false;
            }
            if ((want_rx != 0U) && (GPS_ConfigIsValid(&rc) == 0U))
            {
                return false;
            }
            if (GpsNav_SetConfig(&nc) == 0U)
            {
                return false;
            }
            if (want_rx != 0U)
            {
                (void)GPS_RequestConfig(&rc);
            }
            g_last_pid_code = GPS_CONFIG_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_MOTOR_MAP_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t map[MOTOR_IDX_COUNT];
            for (uint8_t i = 0U; i < MOTOR_IDX_COUNT; i++)
            {
                const int16_t v = pkt.values[1U + i];
                map[i] = (uint8_t)(((v >= 1) && (v <= 4)) ? v : 0);
            }
            const uint8_t ok = (uint8_t)(((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_TEST)) &&
                                         (PWM_SetMotorMap(map) != 0U));
            g_last_pid_code = (ok != 0U) ? MOTOR_MAP_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_DEBUG_MOTOR_MAGIC)
        {
            float duty[4];
            for (uint8_t i = 0U; i < 4U; i++)
            {
                duty[i] = (float)pkt.values[1U + i] / DEBUG_MOTOR_RX_SCALE;
            }
            const uint8_t ok = (uint8_t)((FlightMode_Get() == SYSTEM_MODE_DEBUG) &&
                                         (DebugMode_Command(duty, HAL_GetTick()) != 0U));
            g_last_pid_code = (ok != 0U) ? DEBUG_MOTOR_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_FILTER_BYPASS_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            const uint8_t ok = (uint8_t)((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_SAFETY1) ||
                                         (m == SYSTEM_MODE_DEBUG));
            if (ok != 0U)
                Prefilter_SetBypass((uint8_t)pkt.values[1]);
            g_last_pid_code = (ok != 0U) ? FILTER_BYPASS_ACK_CODE : FILTER_BYPASS_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_MAG_CAL_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t ok = (uint8_t)(m == SYSTEM_MODE_DEBUG);
            if (ok != 0U)
            {
                if (((uint16_t)pkt.values[1U + MAG_CAL_N_VALUES] & RX_MAG_CAL_FLAG_DEFAULT) != 0U)
                {
                    IMU_MagCalDefault();
                }
                else
                {
                    int16_t q[MAG_CAL_N_VALUES];
                    memcpy(q, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values) + sizeof(int16_t),
                           sizeof(q));
                    ok = IMU_MagCalSet(q);
                }
            }
            g_last_pid_code = (ok != 0U) ? MAG_CAL_ACK_CODE : MAG_CAL_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_FAULT_CLEAR_MAGIC)
        {
            const uint32_t mask = (uint32_t)(uint16_t)pkt.values[1] |
                                  ((uint32_t)(uint16_t)pkt.values[2] << 16);
            Fault_Clear(mask);
            g_last_pid_code = FAULT_CLEAR_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return true;
        }

        if (pkt.values[0] == (int16_t)RX_ARM_PERMIT_MAGIC)
        {
            const uint8_t ok = ArmCheck_Grant();
            g_last_pid_code = (ok != 0U) ? ARM_PERMIT_ACK_CODE : ARM_PERMIT_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_POS_HOLD_MAGIC)
        {
            g_last_pid_code = POS_HOLD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return false;
        }

        if (pkt.values[0] == (int16_t)RX_INS_CFG_MAGIC)
        {
            const SystemMode_t m = FlightMode_Get();
            uint8_t ok = (uint8_t)((m == SYSTEM_MODE_SAFETY) || (m == SYSTEM_MODE_SAFETY1) ||
                                   (m == SYSTEM_MODE_DEBUG));
            if (ok != 0U)
                ok = InsApp_Command((uint16_t)pkt.values[1], (uint16_t)pkt.values[2]);
            if (ok != 0U)
                TOF_SetEnabled((uint8_t)(((uint16_t)pkt.values[2] & INS_EG_FLAG_TOF_OFF) == 0U));
            g_last_pid_code = (ok != 0U) ? INS_CFG_ACK_CODE : INS_CFG_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_TELEM_VARS_MAGIC)
        {
            int16_t vals[18];
            memcpy(vals, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values), sizeof(vals));
            const uint8_t ok = TelemVars_Command(vals, (uint8_t)(sizeof(vals) / sizeof(vals[0])));
            g_last_pid_code = (ok != 0U) ? TELEM_VARS_ACK_CODE : TELEM_VARS_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_TELEM_CFG_MAGIC)
        {
            const uint16_t fn = (uint16_t)pkt.values[2];
            int16_t vals[3U * TB_ENTRIES_PER_CMD];
            memcpy(vals, (const uint8_t *)&pkt + offsetof(RxResetSensors_t, values) + 3U * sizeof(int16_t),
                   sizeof(vals));
            const uint8_t ok = (uint8_t)((pkt.values[1] >= 0) &&
                                         (TelemBlocks_ConfigChunk((uint8_t)pkt.values[1], (uint8_t)(fn >> 8),
                                                                  (uint8_t)(fn & 0xFFU), vals) != 0U));
            g_last_pid_code = (ok != 0U) ? TELEM_CFG_ACK_CODE : TELEM_CFG_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] == (int16_t)RX_MOTOR_TEST_MAGIC)
        {
            const float duty = (float)pkt.values[3] / 1000.0f;
            const uint16_t duration_ms = (uint16_t)((pkt.values[4] > 0) ? pkt.values[4] : 0);
            const uint8_t is_stop = (uint8_t)((duty <= 0.0f) || (duration_ms == 0U));
            uint8_t ok;
            if (is_stop != 0U)
            {
                PWM_MotorTest_Stop();
                ok = 1U;
            }
            else
            {
                ok = (uint8_t)((FlightMode_Get() == SYSTEM_MODE_TEST) &&
                               (pkt.values[2] >= 0) && (pkt.values[2] < (int16_t)MOTOR_IDX_COUNT) &&
                               (PWM_MotorTest_Start((MotorTestTarget_t)pkt.values[1],
                                                    (uint8_t)pkt.values[2], duty,
                                                    duration_ms, HAL_GetTick()) != 0U));
            }
            g_last_pid_code = (ok != 0U) ? MOTOR_TEST_ACK_CODE : MOTOR_CMD_REJECT_ACK_CODE;
            g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            return (ok != 0U);
        }

        if (pkt.values[0] != (int16_t)RX_RESET_SENSORS_MAGIC)
        {
            return false;
        }
        for (uint8_t i = 1U; i < 18U; i++)
        {
            if (pkt.values[i] != 0)
            {
                return false;
            }
        }
        {
            #define RESET_DEDUP_MS 4000U
            static uint8_t have_reset_seq = 0U;
            static uint16_t last_reset_seq16 = 0U;
            static uint32_t last_reset_ms = 0U;
            const uint16_t seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);
            const uint32_t now_ms = HAL_GetTick();
            g_last_pid_code = RESET_SENSORS_ACK_CODE;
            g_last_pid_seq16 = seq16;
            if ((have_reset_seq != 0U) && (seq16 == last_reset_seq16) &&
                ((now_ms - last_reset_ms) < RESET_DEDUP_MS))
            {
                return true;
            }
            have_reset_seq = 1U;
            last_reset_seq16 = seq16;
            last_reset_ms = now_ms;
        }
        Scheduler_RequestSensorReset(RESET_SOURCE_PC);
        return true;
    }

    if ((id == RX_PID_RATE_ANGLE_ID) && (length == sizeof(RxPidRateAngle_t)))
    {
        RxPidRateAngle_t pkt;
        int16_t rate_gains[3][3];
        int16_t angle_gains[3][3];
        memcpy(&pkt, payload, sizeof(pkt));
        memcpy(rate_gains, pkt.rate, sizeof(rate_gains));
        memcpy(angle_gains, pkt.angle, sizeof(angle_gains));

        applyPid3(&sys->rate_ctrl.p, &sys->rate_ctrl.q, &sys->rate_ctrl.r, rate_gains);
        applyPid3(&sys->angle_ctrl.roll, &sys->angle_ctrl.pitch, &sys->angle_ctrl.yaw, angle_gains);

        g_rate_angle_pid_received = 1U;
        g_last_pid_code = 1;
        g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);

        return true;
    }

    if ((id == RX_PID_POS_VEL_ID) && (length == sizeof(RxPidPosVel_t)))
    {
        RxPidPosVel_t pkt;
        int16_t pos_gains[3][3];
        int16_t vel_gains[3][3];
        memcpy(&pkt, payload, sizeof(pkt));
        memcpy(pos_gains, pkt.position, sizeof(pos_gains));
        memcpy(vel_gains, pkt.velocity, sizeof(vel_gains));

        applyPid3(&sys->position_ctrl.x, &sys->position_ctrl.y, &sys->position_ctrl.z, pos_gains);
        applyPid3(&sys->velocity_ctrl.vx, &sys->velocity_ctrl.vy, &sys->velocity_ctrl.vz, vel_gains);

        g_last_pid_code = 2;
        g_last_pid_seq16 = (uint16_t)(pkt.sequence & 0xFFFFu);

        return true;
    }

    return false;
}
