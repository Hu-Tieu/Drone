/* ============================================================
 *  task_table.c - bang tac vu + pipeline xu ly moi mau IMU
 * ============================================================ */
#include "6_Runtime/task_table.h"
#include "flight_system.h"
#include "main.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "RF24/telem_blocks.h"
#include "TOF/tof.h"
#include "Battery/battery.h"
#include "5_Supervisor/debug_mode.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/rc_failsafe.h"
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/health.h"
#include "5_Supervisor/battery_monitor.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include <string.h>
#include <math.h>

/* ============================================================
 *          dt THAT cua cac buoc (timestamp mau IMU)
 * ============================================================ */
#define LOOP_DT_MAX_S        0.020f
#define IMU_GAP_RATIO        1.5f

typedef struct {
    uint32_t last_cyc;
    uint8_t  valid;
} LoopClock_t;

static LoopClock_t clk_gyro, clk_accel, clk_rate, clk_angle, clk_velocity;
static uint32_t imu_gap_count = 0U;

static float loop_clock_dt(LoopClock_t *c, uint32_t now_cyc, float nominal)
{
    float dt = nominal;
    if (c->valid != 0U)
    {
        dt = Timebase_ElapsedS(now_cyc, c->last_cyc);
        if (dt < 0.25f * nominal)
            dt = 0.25f * nominal;
        else if (dt > LOOP_DT_MAX_S)
            dt = LOOP_DT_MAX_S;
    }
    c->last_cyc = now_cyc;
    c->valid = 1U;
    return dt;
}

uint32_t Scheduler_GetImuGapCount(void)
{
    return imu_gap_count;
}

/* ============================================================
 *                   Scheduler rate checks
 * ============================================================ */
#if (GYRO_UPDATE_HZ % RATE_LOOP_HZ) != 0U
#error "RATE_LOOP_HZ must divide GYRO_UPDATE_HZ"
#endif
#if (GYRO_UPDATE_HZ % ANGLE_LOOP_HZ) != 0U
#error "ANGLE_LOOP_HZ must divide GYRO_UPDATE_HZ"
#endif
#if (GYRO_UPDATE_HZ % ACCEL_UPDATE_HZ) != 0U
#error "ACCEL_UPDATE_HZ must divide GYRO_UPDATE_HZ"
#endif
#if (GYRO_UPDATE_HZ % MAG_UPDATE_HZ) != 0U
#error "MAG_UPDATE_HZ must divide GYRO_UPDATE_HZ"
#endif

static uint8_t pid_active_last_tick = 0U;
static volatile uint32_t gyro_read_tick = 0U;
static uint32_t gyro_pipeline_count = 0U;

void TaskTable_ResetPipeline(void)
{
    pid_active_last_tick = 0U;
    gyro_read_tick = 0U;
    gyro_pipeline_count = 0U;
}

/* ============================================================
 *                       Task handlers
 * ============================================================ */

void Scheduler_GyroReadFromISR(void) {
    const uint8_t read_accel = ((gyro_read_tick % (GYRO_UPDATE_HZ / ACCEL_UPDATE_HZ)) == 0U);
    const uint8_t read_mag   = ((gyro_read_tick % (GYRO_UPDATE_HZ / MAG_UPDATE_HZ)) == 0U);

    (void)IMU_ReadScheduled(read_accel, read_mag);
    gyro_read_tick++;
}

static void gyro_process_sample(ControlSystem_t *sys, uint8_t imu_mode);

static void handle_gyro_update_pipeline(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    uint8_t imu_mode;

    while (IMU_PopSample(&sys->sensor.imu, &imu_mode) != 0U) {
        gyro_process_sample(sys, imu_mode);
    }
}

static void gyro_process_sample(ControlSystem_t *sys, uint8_t imu_mode) {
    const uint32_t t_sample = sys->sensor.imu.t_cyc;
    gyro_pipeline_count++;

    Prefilter_ApplyTempComp(sys, imu_mode);
    InsApp_OnGyro(&sys->sensor.imu);
    const uint32_t t_imu01 = (imu_mode >= 1U) ? TelemBlocks_Tick01FromCyc(t_sample) : 0U;

    sys->state.dt_gyro = loop_clock_dt(&clk_gyro, t_sample, 1.0f / (float)GYRO_UPDATE_HZ);
    if (sys->state.dt_gyro > IMU_GAP_RATIO / (float)GYRO_UPDATE_HZ)
    {
        imu_gap_count++;
        Fault_Report(FAULT_IMU_GAP, DRV_ERR_STALE, (uint32_t)(sys->state.dt_gyro * 1.0e6f));
    }

    /* ============================================================
     *                       GYRO LPF 800Hz
     * ============================================================ */

     Prefilter_Gyro(&sys->sensor, &sys->state, &sys->gyro_lpf);
     {
         const float dx = sys->sensor.imu.gx - (sys->state.omega_body.x + sys->state.rate_offset.x);
         const float dy = sys->sensor.imu.gy - (sys->state.omega_body.y + sys->state.rate_offset.y);
         const float dz = sys->sensor.imu.gz - (sys->state.omega_body.z + sys->state.rate_offset.z);
         Diag_AddGyroResidual(dx, dy, dz);
     }
     Attitude_Update(&sys->state, &sys->estimator, GYRO_ANGLE);
     AttSrc_Apply(&sys->att_src, &sys->state, &sys->estimator, sys->state.dt_gyro);

    uint8_t pid_active = FlightMode_PidEnabled(sys);
    if (pid_active != pid_active_last_tick)
    {
        RateCtrl_Reset(&sys->rate_ctrl);
        AngleCtrl_Reset(&sys->angle_ctrl);
        RateCtrl_ResetTorque(&sys->signals.torque_pid);
        pid_active_last_tick = pid_active;
    }

    GroundDetector_Update(sys, pid_active);
    if (GroundDetector_IsOnGround() != 0U)
        GroundDetector_FreezeIntegrators(sys);

    if (FlightMode_Get() == SYSTEM_MODE_SAFETY) {
        RateCtrl_Reset(&sys->rate_ctrl);
        AngleCtrl_Reset(&sys->angle_ctrl);
        RateCtrl_ResetTorque(&sys->signals.torque_pid);

        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
        sys->signals.rate_sp.r = 0.0f;

        sys->rate_ctrl.p.integrator = 0.0f;
        sys->rate_ctrl.q.integrator = 0.0f;
        sys->rate_ctrl.r.integrator = 0.0f;

        sys->rate_ctrl.p.prev_error = 0.0f;
        sys->rate_ctrl.q.prev_error = 0.0f;
        sys->rate_ctrl.r.prev_error = 0.0f;

        MotorOutput_SetZero(&sys->signals.u_esc);
        MotorOutput_Write(&sys->signals.u_esc);
    }

    /* ============================================================
     *                      RATE LOOP 400Hz
     * ============================================================ */
    if ( (gyro_pipeline_count % (GYRO_UPDATE_HZ / RATE_LOOP_HZ)) == 0U) {
        sys->state.dt_rate = loop_clock_dt(&clk_rate, t_sample, 1.0f / (float)RATE_LOOP_HZ);
        if ((FlightMode_Get() == SYSTEM_MODE_TEST) && (PWM_MotorTest_Run(HAL_GetTick()) != 0U))
        {
        }
        else if (FlightMode_Get() == SYSTEM_MODE_DEBUG)
        {
            DebugMode_Run(&sys->signals.u_esc, sys->state.dt_rate, HAL_GetTick(), BatteryMonitor_IsLow());
            MotorOutput_Write(&sys->signals.u_esc);
        }
        else if (FlightMode_Get() == SYSTEM_MODE_TEST)
        {
            float raw_thrust = sys->sensor.ibus.channel[2];
            sys->signals.u_esc.fl = raw_thrust;
            sys->signals.u_esc.fr = raw_thrust;
            sys->signals.u_esc.bl = raw_thrust;
            sys->signals.u_esc.br = raw_thrust;
            MotorOutput_Write(&sys->signals.u_esc);
        }
        else if (FlightMode_PidEnabled(sys))
        {
            RateCtrl_Update(&sys->rate_ctrl, &sys->state,&sys->signals.torque_pid, &sys->signals.rate_sp);

            const float thrust_mix = Command_TiltCompensatedThrust(sys);
            Command_ComputeTorqueTotal(sys, thrust_mix);
            Mixer_Compute(&sys->signals.torque_total, thrust_mix,
                        &sys->signals.motor_desired);

            MotorOutput_InverseModel(&sys->signals.motor_desired,&sys->signals.u_esc, sys->sensor.battery);

            MotorOutput_Write(&sys->signals.u_esc);
        }
        else
        {
            RateCtrl_Reset(&sys->rate_ctrl);
            AngleCtrl_Reset(&sys->angle_ctrl);
            RateCtrl_ResetTorque(&sys->signals.torque_pid);
            sys->signals.rate_sp.p = 0.0f;
            sys->signals.rate_sp.q = 0.0f;
            sys->signals.rate_sp.r = 0.0f;

            if ((FlightMode_Get() == SYSTEM_MODE_IDLE) || (FlightMode_Get() == SYSTEM_MODE_FLIGHT))
            {
                Mixer_Compute(&sys->signals.torque_pid,
                            sys->signals.thrust_sp,
                            &sys->signals.motor_desired);
                MotorOutput_InverseModel(&sys->signals.motor_desired,
                                    &sys->signals.u_esc,
                                    sys->sensor.battery);
                MotorOutput_Write(&sys->signals.u_esc);
            }
        }

        (void)NRF24_Send();
    }

    /* ============================================================
     *                      ACCEL LPF 200Hz
     * ============================================================ */
    if (imu_mode >= 1U) {
        sys->state.dt_accel = loop_clock_dt(&clk_accel, t_sample, 1.0f / (float)ACCEL_UPDATE_HZ);

        {
            float gyro_mean[3];
            const SystemMode_t m_ins = FlightMode_Get();
            const uint8_t motors_off = (uint8_t)((m_ins == SYSTEM_MODE_SAFETY) ||
                                                 ((m_ins == SYSTEM_MODE_DEBUG) &&
                                                  ((DebugMode_Flags() & DEBUG_FLAG_SPINNING) == 0U)));
            InsApp_OnAccel(&sys->sensor.imu, t_imu01, motors_off,
                           GroundDetector_IsOnGround(), gyro_mean);
            TelemBlocks_OnAccel(&sys->sensor.imu, t_imu01, gyro_mean);
            AttSrc_OnInsSample(&sys->att_src, &sys->state);
            Scheduler_SetFlagFromISR(FLAG_INS);
        }
        Prefilter_Accel(&sys->sensor, &sys->state, &sys->accel_lpf);
        {
            const float dx = sys->sensor.imu.ax - (sys->state.accel_body.x + sys->state.accel_offset.x);
            const float dy = sys->sensor.imu.ay - (sys->state.accel_body.y + sys->state.accel_offset.y);
            const float dz = sys->sensor.imu.az - (sys->state.accel_body.z + sys->state.accel_offset.z);
            Diag_AddAccelResidual(dx, dy, dz);
        }
        sys->state.total_thrust = sys->signals.thrust_sp;
        Attitude_Update(&sys->state, &sys->estimator, ACCEL_ANGLE);
        AttSrc_Apply(&sys->att_src, &sys->state, &sys->estimator, 0.0f);
    }

    /* ============================================================
     *                      ANGLE LOOP 200Hz
     * ============================================================ */
    const uint8_t angle_tick = ((gyro_pipeline_count % (GYRO_UPDATE_HZ / ANGLE_LOOP_HZ)) == 0U);
    if (angle_tick)
        sys->state.dt_angle = loop_clock_dt(&clk_angle, t_sample, 1.0f / (float)ANGLE_LOOP_HZ);
    if (FlightMode_GetConfig()->enable_angle &&
        FlightMode_PidEnabled(sys) &&
        angle_tick) {
        AngleCtrl_Update(&sys->angle_ctrl, &sys->state, &sys->signals.angle_sp, &sys->signals.rate_sp);
    }
    else if (FlightMode_GetConfig()->enable_angle && !FlightMode_PidEnabled(sys))
    {
        AngleCtrl_Reset(&sys->angle_ctrl);
        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
    }

    /* ============================================================
     *                    VELOCITY LOOP 100Hz
     * ============================================================ */
    if ((gyro_pipeline_count % (GYRO_UPDATE_HZ / VELOCITY_LOOP_HZ)) == 0U) {
        sys->state.dt_velocity = loop_clock_dt(&clk_velocity, t_sample,
                                               1.0f / (float)VELOCITY_LOOP_HZ);
        Attitude_BodyToWorld(&sys->state);
        AltEst_Update(sys);
        AltSrc_Update(&sys->alt_src, &sys->alt_est, &sys->att_src, sys->state.dt_velocity);

        const uint8_t alt_hold_allow =
            (uint8_t)((((FlightMode_Get() == SYSTEM_MODE_FLIGHT) &&
                        (FlightMode_GetConfig()->enable_velocity != 0U)) ||
                       (RcFailsafe_Descending() != 0U)) &&
                      (GroundDetector_IsOnGround() == 0U) &&
                      (FlightMode_PidEnabled(sys) != 0U));
        const uint8_t alt_airborne =
            (uint8_t)(((FlightMode_Get() == SYSTEM_MODE_FLIGHT) || (FlightMode_Get() == SYSTEM_MODE_IDLE)) &&
                      (GroundDetector_IsOnGround() == 0U) &&
                      (FlightMode_PidEnabled(sys) != 0U));
        AltHold_Update(sys, alt_hold_allow, alt_airborne);
        PosHold_Update(sys, alt_hold_allow, alt_airborne);
    }

    /* ============================================================
     *                    BARO READ + LPF 50Hz
     * ============================================================ */
    if ((gyro_pipeline_count % (GYRO_UPDATE_HZ / BARO_UPDATE_HZ)) == 0U) {
        (void)IMU_ReadBaro(&sys->sensor.baro);
        IMU_BaroStaleCheck(&sys->sensor.baro);
        {
            const uint32_t t_baro01 = TelemBlocks_Tick01();
            TelemBlocks_OnBaro(&sys->sensor.baro, t_baro01);
            InsApp_OnBaro(sys->sensor.baro.pressure, t_baro01);
        }
        Prefilter_Baro(&sys->sensor, &sys->state, &sys->baro_lpf);
    }
     /* ============================================================
      *                        MAG LPF 25Hz
      * ============================================================ */
    if (imu_mode == 2U)
    {
        DebugMode_MagSample();
        TelemBlocks_OnMag(&sys->sensor.imu, t_imu01);
        InsApp_OnMag(&sys->sensor.imu, t_imu01,
                     0.25f * (sys->signals.u_esc.fl + sys->signals.u_esc.fr + sys->signals.u_esc.bl + sys->signals.u_esc.br),
                     sys->sensor.battery);
        Prefilter_Mag(&sys->sensor, &sys->state, &sys->mag_lpf);
        Attitude_Update(&sys->state, &sys->estimator, MAG_ANGLE);
        AttSrc_Apply(&sys->att_src, &sys->state, &sys->estimator, 0.0f);
    }
    /* ============================================================
     *                     POSITION LOOP 25Hz
     * ============================================================ */
    if (FlightMode_GetConfig()->enable_position && (gyro_pipeline_count % (GYRO_UPDATE_HZ / POSITION_LOOP_HZ)) == 0U) {
    }

    Calibration_Process(sys);
}

static void handle_vbat_half(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    BatteryMonitor_OnSample(&sys->sensor.battery, BATTERY_BUF_HALF);
}
static void handle_vbat_full(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    BatteryMonitor_OnSample(&sys->sensor.battery, BATTERY_BUF_FULL);
}

static void handle_rf24(SchedulerContext_t *ctx) {
    (void)ctx;
    NRF24_IRQHandler();
    NRF24_ChainSend();
}

static void handle_receiver(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (Receiver_ProcessIBUS(&g_receiver, &sys->sensor.ibus) &&
        (RcFailsafe_OnFrame(sys) == 0U)) {
        SystemMode_t requested_mode = Receiver_DecodeMode(&sys->sensor.ibus);
        FlightMode_HandleRequest(sys, requested_mode);
        InsApp_RcSelect(Receiver_Switches()->swd, sys->gps_nav.gps_ok,
                        (uint8_t)(FlightMode_Get() == SYSTEM_MODE_SAFETY));
        Setpoint_FromReceiver(&sys->sensor, &sys->signals, FlightMode_Get());
    }
}

static void handle_gps(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (GPS_Process(&sys->sensor.gps) != 0U)
    {
        GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(FlightMode_Get() >= SYSTEM_MODE_TEST));
        const uint32_t t_gps01 = TelemBlocks_Tick01();
        TelemBlocks_OnGps(&sys->sensor.gps, t_gps01);
        InsApp_OnGps(&sys->sensor.gps, t_gps01);
    }
    TelemBlocks_OnGpsCov(&sys->sensor.gps, TelemBlocks_Tick01());
}

static void handle_tof(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    const uint32_t c0 = Diag_Cycles();
    uint8_t sample_valid = 0U;
    const DrvStatus_t st = TOF_Read(&tof_last_distance_mm, &sample_valid);
    const uint32_t dc = DWT->CYCCNT - c0;
    Diag_RecordTofRead(dc);
    if (st == DRV_ERR_BUSY)
        return;
    uint16_t epoch = (uint16_t)(tof_sample_sequence & 0x4000U);
    uint16_t sample_count = (uint16_t)((tof_sample_sequence + 1U) & 0x3FFFU);
    tof_sample_sequence = (uint16_t)(epoch | sample_count |
        (sample_valid != 0U ? 0x8000U : 0U));
    sys->sensor.distance = tof_last_distance_mm;
    const uint32_t t_tof01 = TelemBlocks_Tick01();
    TofQuality_t tof_q;
    TOF_GetQuality(&tof_q);
    TelemBlocks_OnTof((int16_t)tof_last_distance_mm, tof_sample_sequence, t_tof01, &tof_q);
    InsApp_OnTof((int16_t)tof_last_distance_mm, tof_q.sigma_x10, sample_valid, t_tof01);
}

static void handle_lower(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    (void)Receiver_CheckLink(&g_receiver);
    RcFailsafe_Update(sys, HAL_GetTick());
    BatteryMonitor_Service(HAL_GetTick(), (uint8_t)(FlightMode_Get() == SYSTEM_MODE_SAFETY));
    Health_Update(sys, HAL_GetTick());
    ArmCheck_Update(sys, HAL_GetTick());
    (void)TOF_Watchdog(HAL_GetTick(), (uint8_t)(FlightMode_Get() == SYSTEM_MODE_SAFETY));
    if ((PWM_MotorTest_IsActive() != 0U) &&
        ((FlightMode_Get() != SYSTEM_MODE_TEST) || (PWM_MotorTest_Run(HAL_GetTick()) == 0U)))
        PWM_MotorTest_Stop();
    GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(FlightMode_Get() >= SYSTEM_MODE_TEST));
    GPS_ServiceLink((uint8_t)(FlightMode_Get() == SYSTEM_MODE_SAFETY));
    GPS_ServiceConfig((uint8_t)(FlightMode_Get() == SYSTEM_MODE_SAFETY));
}

static void handle_ins(SchedulerContext_t *ctx) {
    (void)ctx;
    if (InsApp_Service() != 0U)
        Scheduler_SetFlagFromISR(FLAG_INS);
}

/* ============================================================
 *                      Scheduler table
 * ============================================================ */
const SchedulerTask_t scheduler_tasks[] = {
    {FLAG_GYRO_UPDATE,       handle_gyro_update_pipeline},
    {FLAG_VBAT_HALF_UPDATE,  handle_vbat_half},
    {FLAG_VBAT_FULL_UPDATE,  handle_vbat_full},
    {FLAG_RF24_IRQ,          handle_rf24},
    {FLAG_RECEIVER_IBUS,     handle_receiver},
    {FLAG_GPS,               handle_gps},
    {FLAG_VL53CX_IRQ,        handle_tof},
    {FLAG_LOWER_LOOP,        handle_lower},
    {FLAG_INS,               handle_ins},
};
const int num_scheduler_tasks = sizeof(scheduler_tasks) / sizeof(scheduler_tasks[0]);

/* ============================================================
 *                      Scheduler runner
 * ============================================================ */
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx) {
    for (const SchedulerTask_t *t = scheduler_tasks;
         t < scheduler_tasks + num_scheduler_tasks; ++t) {
        if (*pending_flags & t->flag) {
            *pending_flags &= ~t->flag;
            const uint32_t c0 = Diag_Cycles();
            t->handler(ctx);
            const uint32_t dc = DWT->CYCCNT - c0;
            Diag_RecordTask(dc, (uint8_t)(t - scheduler_tasks));
        }
    }
}
