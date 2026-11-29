/* =====================================================================
 * task_table.c - bang tac vu + pipeline xu ly moi mau IMU
 *   Tan so  : gyro pipeline 800 Hz; cac tac vu khac theo co ngat
 *   Vao     : co (g_flag) tu scheduler.c / callback DMA
 *   Ra      : goi cac khau 1_Estimation -> 3_Control -> 4_Actuation theo dung nhip
 *   Goi boi : main.c (Scheduler_RunTasks trong main loop)
 * ===================================================================== */
#include "6_Runtime/task_table.h"
#include "flight_system.h"
#include "main.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "TOF/tof.h"
#include "Battery/battery.h"
#include <string.h>
#include <math.h>

/* ---------------- dt THAT cua cac buoc (timestamp mau IMU) ----------------
 * Moi buoc (gyro, accel, rate, angle, velocity) nho timestamp lan chay truoc;
 * dt = hieu 2 timestamp MAU (khong phai luc xu ly: mau tre trong hang doi van
 * co dt dung). Kep [0.25 x danh dinh, LOOP_DT_MAX_S]: tren 20 ms (= hang doi
 * day / IMU ket) thi gia tri gyro le 1 mau khong con dai dien -> khong tich
 * phan qua dai. Lan dau (chua co moc) -> dt danh dinh. */
#define LOOP_DT_MAX_S        0.020f
#define IMU_GAP_RATIO        1.5f     /* dt gyro > 1.5 chu ky -> dem 1 lan mat/tre mau */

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

uint8_t Scheduler_GetImuGapCount(void)
{
    return (uint8_t)(imu_gap_count & 0xFFU);
}

/* ---------------- Scheduler rate checks ---------------- */
// Ensure slower loops divide evenly into gyro update rate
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
static uint32_t gyro_read_tick = 0U;
static uint32_t gyro_pipeline_count = 0U;

void TaskTable_ResetPipeline(void)
{
    pid_active_last_tick = 0U;
    gyro_read_tick = 0U;
    gyro_pipeline_count = 0U;
}

/* ---------------- Task handlers ---------------- */

// Goi tu ngat TIM6 o GYRO_UPDATE_HZ: phat lenh doc IMU (DMA), kem accel/mag khi toi luot.
// Chay trong ngat nen van doc du 800 mau/s ke ca khi main loop dang ban (ToF).
void Scheduler_GyroReadFromISR(void) {
    const uint8_t read_accel = ((gyro_read_tick % (GYRO_UPDATE_HZ / ACCEL_UPDATE_HZ)) == 0U);
    const uint8_t read_mag   = ((gyro_read_tick % (GYRO_UPDATE_HZ / MAG_UPDATE_HZ)) == 0U);

    (void)IMU_ReadScheduled(read_accel, read_mag);
    gyro_read_tick++;
}

static void gyro_process_sample(ControlSystem_t *sys, uint8_t imu_mode);

// Gyro DMA xong (mau nam trong hang doi IMU): xu ly LAN LUOT tung mau dang cho.
// Neu main loop vua bi chan (ToF), cac mau bi tre duoc tinh bu theo dung thu tu
// -> loc / uoc luong goc / rate loop khong mat du lieu.
static void handle_gyro_update_pipeline(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    uint8_t imu_mode;

    while (IMU_PopSample(&sys->sensor.imu, &imu_mode) != 0U) {
        gyro_process_sample(sys, imu_mode);
    }
}

// Xu ly 1 mau IMU: estimator + cac vong dieu khien (giong pipeline cu).
// imu_mode: 0 chi gyro, 1 co accel moi, 2 co accel + mag moi.
static void gyro_process_sample(ControlSystem_t *sys, uint8_t imu_mode) {
    const uint32_t t_sample = sys->sensor.imu.t_cyc;
    gyro_pipeline_count++;

    /* Bu nhiet gyro/accel truoc moi buoc (LPF, calib reset, CF) */
    Controller_ApplyTempComp(sys, imu_mode);

    sys->state.dt_gyro = loop_clock_dt(&clk_gyro, t_sample, 1.0f / (float)GYRO_UPDATE_HZ);
    if (sys->state.dt_gyro > IMU_GAP_RATIO / (float)GYRO_UPDATE_HZ)
        imu_gap_count++;

    /* =====================================================
     *                   GYRO LPF 800Hz
     * ===================================================== */

     Gyro_LPF(&sys->sensor, &sys->state, &sys->estimator, &sys->gyro_lpf);
     {
         /* Rung: phan gyro tho ma LPF da loai (thanh phan tan so cao, vd cong huong) */
         const float dx = sys->sensor.imu.gx - (sys->state.omega_body.x + sys->state.rate_offset.x);
         const float dy = sys->sensor.imu.gy - (sys->state.omega_body.y + sys->state.rate_offset.y);
         const float dz = sys->sensor.imu.gz - (sys->state.omega_body.z + sys->state.rate_offset.z);
         Diag_AddGyroResidual(dx, dy, dz);
     }
     Estimator_Angle(&sys->state, &sys->estimator, GYRO_ANGLE);

    uint8_t pid_active = FlightMode_PidEnabled(sys);
    if (pid_active != pid_active_last_tick)
    {
        Rate_PID_Reset(&sys->rate_ctrl);
        Angle_PID_Reset(&sys->angle_ctrl);
        Torque_PID_Reset(&sys->signals.torque_pid);
        pid_active_last_tick = pid_active;
    }

    GroundDetector_Update(sys, pid_active);
    if (Scheduler_IsOnGround() != 0U)
        GroundDetector_FreezeIntegrators(sys);

    if (Scheduler_GetMode() == SYSTEM_MODE_SAFETY) {
        Rate_PID_Reset(&sys->rate_ctrl);
        Angle_PID_Reset(&sys->angle_ctrl);
        Torque_PID_Reset(&sys->signals.torque_pid);

        /* Ensure rate setpoints and PID internals are forced to zero
         * so telemetry cannot report stale offsets while in SAFETY mode */
        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
        sys->signals.rate_sp.r = 0.0f;

        sys->rate_ctrl.p.integrator = 0.0f;
        sys->rate_ctrl.q.integrator = 0.0f;
        sys->rate_ctrl.r.integrator = 0.0f;

        sys->rate_ctrl.p.prev_error = 0.0f;
        sys->rate_ctrl.q.prev_error = 0.0f;
        sys->rate_ctrl.r.prev_error = 0.0f;

        /* also zero motor commands / ESC outputs for safety */
        ESC_Force(&sys->signals.u_esc);
        ESC_Output(&sys->signals.u_esc);
    }

    /* =====================================================
     *                   RATE LOOP 400Hz
     * ===================================================== */
    if ( (gyro_pipeline_count % (GYRO_UPDATE_HZ / RATE_LOOP_HZ)) == 0U) {
        sys->state.dt_rate = loop_clock_dt(&clk_rate, t_sample, 1.0f / (float)RATE_LOOP_HZ);
        if ((Scheduler_GetMode() == SYSTEM_MODE_TEST) && (PWM_MotorTest_Run(HAL_GetTick()) != 0U))
        {
            /* Test 1 motor tu PC: bo qua can ga, PWM da xuat trong PWM_MotorTest_Run */
        }
        else if (Scheduler_GetMode() == SYSTEM_MODE_TEST)
        {
            float raw_thrust = sys->sensor.ibus.channel[2];
            sys->signals.u_esc.fl = raw_thrust;
            sys->signals.u_esc.fr = raw_thrust;
            sys->signals.u_esc.bl = raw_thrust;
            sys->signals.u_esc.br = raw_thrust;
            ESC_Output(&sys->signals.u_esc);
        }
        else if (FlightMode_PidEnabled(sys))
        {
            Controller_Rate_Loop(&sys->rate_ctrl, &sys->state,&sys->signals.torque_pid, &sys->signals.rate_sp);

            /* torque_total = PID + feedforward bu lech trong tam (tu PC) */
            const float thrust_mix = Control_TiltCompensatedThrust(sys);
            Controller_ComputeTorqueTotal(sys, thrust_mix);
            Motor_Mixer(&sys->signals.torque_total, thrust_mix,
                        &sys->signals.motor_desired);

            Motor_Inverse_Model(&sys->signals.motor_desired,&sys->signals.u_esc, sys->sensor.battery);

            ESC_Output(&sys->signals.u_esc);
        }
        else
        {
            Rate_PID_Reset(&sys->rate_ctrl);
            Angle_PID_Reset(&sys->angle_ctrl);
            Torque_PID_Reset(&sys->signals.torque_pid);
            sys->signals.rate_sp.p = 0.0f;
            sys->signals.rate_sp.q = 0.0f;
            sys->signals.rate_sp.r = 0.0f;

            if ((Scheduler_GetMode() == SYSTEM_MODE_IDLE) || (Scheduler_GetMode() == SYSTEM_MODE_FLIGHT))
            {
                Motor_Mixer(&sys->signals.torque_pid,
                            sys->signals.thrust_sp,
                            &sys->signals.motor_desired);
                Motor_Inverse_Model(&sys->signals.motor_desired,
                                    &sys->signals.u_esc,
                                    sys->sensor.battery);
                ESC_Output(&sys->signals.u_esc);
            }
        }
        

        NRF24_Send();
        
    }

    /* =====================================================
     *                   ACCEL LPF 200Hz
     * ===================================================== */
    /* Theo du lieu: chi chay khi mau nay co accel moi (thay cho dem modulo,
     * de khong lech nhip neu co mau gyro bi mat). */
    if (imu_mode >= 1U) {
        sys->state.dt_accel = loop_clock_dt(&clk_accel, t_sample, 1.0f / (float)ACCEL_UPDATE_HZ);

        Accel_LPF(&sys->sensor, &sys->state,&sys->estimator, &sys->accel_lpf);
        {
            /* Rung accel: phan accel tho ma LPF da loai */
            const float dx = sys->sensor.imu.ax - (sys->state.accel_body.x + sys->state.accel_offset.x);
            const float dy = sys->sensor.imu.ay - (sys->state.accel_body.y + sys->state.accel_offset.y);
            const float dz = sys->sensor.imu.az - (sys->state.accel_body.z + sys->state.accel_offset.z);
            Diag_AddAccelResidual(dx, dy, dz);
        }
        sys->state.total_thrust = sys->signals.thrust_sp;
        Estimator_Angle(&sys->state, &sys->estimator, ACCEL_ANGLE);
        /* (cfg = &mode_table[mode] cu da bo: cfg luon dong bo voi mode trong flight_mode.c) */
    }

    /* =====================================================
     *                   ANGLE LOOP 200Hz
     * ===================================================== */
    const uint8_t angle_tick = ((gyro_pipeline_count % (GYRO_UPDATE_HZ / ANGLE_LOOP_HZ)) == 0U);
    if (angle_tick)   /* do ca khi vong goc tat -> lan bat lai co dt dung */
        sys->state.dt_angle = loop_clock_dt(&clk_angle, t_sample, 1.0f / (float)ANGLE_LOOP_HZ);
    if (FlightMode_GetConfig()->enable_angle &&
        FlightMode_PidEnabled(sys) &&
        angle_tick) {
        Controller_Angle_Loop(&sys->angle_ctrl, &sys->state, &sys->signals.angle_sp, &sys->signals.rate_sp);
    }
    else if (FlightMode_GetConfig()->enable_angle && !FlightMode_PidEnabled(sys))
    {
        Angle_PID_Reset(&sys->angle_ctrl);
        sys->signals.rate_sp.p = 0.0f;
        sys->signals.rate_sp.q = 0.0f;
    }

    /* =====================================================
     *                   VELOCITY LOOP 100Hz
     * ===================================================== */
    if ((gyro_pipeline_count % (GYRO_UPDATE_HZ / VELOCITY_LOOP_HZ)) == 0U) {
        sys->state.dt_velocity = loop_clock_dt(&clk_velocity, t_sample,
                                               1.0f / (float)VELOCITY_LOOP_HZ);
        /* Uoc luong do cao chay moi mode de da hoi tu truoc khi bat giu do cao */
        Convert_BodyToWorld(&sys->state);
        AltEst_Update(sys);

        /* Giu do cao: chi o FLIGHT, da cat canh, PID dang chay */
        const uint8_t alt_hold_allow =
            (uint8_t)((Scheduler_GetMode() == SYSTEM_MODE_FLIGHT) &&
                      (FlightMode_GetConfig()->enable_velocity != 0U) &&
                      (Scheduler_IsOnGround() == 0U) &&
                      (FlightMode_PidEnabled(sys) != 0U));
        /* Dang bay o IDLE/FLIGHT: thoat giu do cao thi chuyen muot ve ga tay */
        const uint8_t alt_airborne =
            (uint8_t)(((Scheduler_GetMode() == SYSTEM_MODE_FLIGHT) || (Scheduler_GetMode() == SYSTEM_MODE_IDLE)) &&
                      (Scheduler_IsOnGround() == 0U) &&
                      (FlightMode_PidEnabled(sys) != 0U));
        AltHold_Update(sys, alt_hold_allow, alt_airborne);
    }

    /* =====================================================
    *                   BARO READ + LPF 50Hz
    * ===================================================== */
    if ((gyro_pipeline_count % (GYRO_UPDATE_HZ / BARO_UPDATE_HZ)) == 0U) {
        Read_Barometer(&sys->sensor.baro);
        Barometer_LPF(&sys->sensor, &sys->state, &sys->estimator, &sys->baro_lpf);
    }
     /* =====================================================
     *                   MAG LPF 25Hz
     * ===================================================== */
    if (imu_mode == 2U)
    {
        Mag_LPF(&sys->sensor, &sys->state,&sys->estimator, &sys->mag_lpf);
        Estimator_Angle(&sys->state, &sys->estimator, MAG_ANGLE);
    }
    /* =====================================================
     *                   POSITION LOOP 25Hz
     * ===================================================== */
    if (FlightMode_GetConfig()->enable_position && (gyro_pipeline_count % (GYRO_UPDATE_HZ / POSITION_LOOP_HZ)) == 0U) {

        
    }

    /* Process one calibration sample per gyro cycle after estimator updates. */
    Controller_ProcessResetCalibration(sys);
}

/* Battery voltage update handlers */
static void handle_vbat_half(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    ADC_GetVbat(&sys->sensor.battery, ADC_CHANNEL_VBAT_HALF);
    BatteryMonitor_Update(sys->sensor.battery);
}
static void handle_vbat_full(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    ADC_GetVbat(&sys->sensor.battery, ADC_CHANNEL_VBAT_FULL);
    BatteryMonitor_Update(sys->sensor.battery);
}

/* RF24 IRQ handler */
static void handle_rf24(SchedulerContext_t *ctx) {
    (void)ctx;
    NRF24_IRQHandler();
}

/* Process receiver IBUS data and map to control signals */
static void handle_receiver(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (Receiver_ProcessIBUS(&g_receiver, &sys->sensor.ibus)) {
        SystemMode_t requested_mode = Receiver_Decode_CH45(&sys->sensor.ibus);
        FlightMode_HandleRequest(sys, requested_mode);   /* dieu kien ARM, doi che do */
        Receiver_Mapping(&sys->sensor, &sys->signals, Scheduler_GetMode());
    }
}

/* GPS: parse byte moi tu USART1, NAV-PVT -> sys->sensor.gps */
static void handle_gps(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (GPS_Process(&sys->sensor.gps) != 0U)
        GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(Scheduler_GetMode() >= SYSTEM_MODE_TEST));
}

/* Read TOF sensor if enabled */
static void handle_tof(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (tof_enabled) {
        const uint32_t c0 = Diag_Cycles();
        uint8_t sample_valid = TOF_distance(&tof_last_distance_mm);
        const uint32_t dc = DWT->CYCCNT - c0;
        Diag_RecordTofRead(dc);
        if (sample_valid == TOF_PENDING)
            return;   /* pha 1 DMA: cho callback goi lai, chua co mau moi */
        uint16_t epoch = (uint16_t)(tof_sample_sequence & 0x4000U);
        uint16_t sample_count = (uint16_t)((tof_sample_sequence + 1U) & 0x3FFFU);
        tof_sample_sequence = (uint16_t)(epoch | sample_count |
            (sample_valid != 0U ? 0x8000U : 0U));
        sys->sensor.distance = tof_last_distance_mm;
    }
}

/* Lower-priority placeholder */
static void handle_lower(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    /* 10 Hz: iBUS mat frame > 100 ms -> khoi dong lai UART5 + DMA */
    (void)Receiver_CheckLink(&g_receiver);
    /* 10 Hz: ToF treo (DMA histogram khong xong / mat ngat) -> khoi dong lai.
     * Reset day du (blocking) chi khi SAFETY (dang khong bay). */
    (void)TOF_Watchdog(HAL_GetTick(), (uint8_t)(Scheduler_GetMode() == SYSTEM_MODE_SAFETY));
    /* 10 Hz: du phong timeout test motor neu vong gyro ngung chay (IMU loi) */
    if ((PWM_MotorTest_IsActive() != 0U) &&
        ((Scheduler_GetMode() != SYSTEM_MODE_TEST) || (PWM_MotorTest_Run(HAL_GetTick()) == 0U)))
        PWM_MotorTest_Stop();
    /* 10 Hz: phat hien mat goi GPS (khong co NAV-PVT moi thi handle_gps khong chay) */
    GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(Scheduler_GetMode() >= SYSTEM_MODE_TEST));
    /* 10 Hz: gui cau hinh GPS tu PC (lenh 'GC'), chi khi SAFETY (TX blocking ~3 ms) */
    GPS_ServiceConfig((uint8_t)(Scheduler_GetMode() == SYSTEM_MODE_SAFETY));
}

/* ---------------- Scheduler table ---------------- */
const SchedulerTask_t scheduler_tasks[] = {
    {FLAG_GYRO_UPDATE,       handle_gyro_update_pipeline},
    {FLAG_VBAT_HALF_UPDATE,  handle_vbat_half},
    {FLAG_VBAT_FULL_UPDATE,  handle_vbat_full},
    {FLAG_RF24_IRQ,          handle_rf24},
    {FLAG_RECEIVER_IBUS,     handle_receiver},
    {FLAG_GPS,               handle_gps},
    {FLAG_VL53CX_IRQ,        handle_tof},
    {FLAG_LOWER_LOOP,        handle_lower},
};
const int num_scheduler_tasks = sizeof(scheduler_tasks) / sizeof(scheduler_tasks[0]);

/* ---------------- Scheduler runner ---------------- */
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
