#include "controller_scheduler_tasks.h"
#include "controller_scheduler.h"
#include "main.h"
#include "controller_main.h"
#include "IMU/imu.h"
#include "PWM/PWM.h"
#include "RF24/rf24.h"
#include "TOF/tof.h"
#include "Battery/battery.h"
#include "timebase.h"
#include <string.h>
#include <math.h>

/* ---------------- Chan doan (telemetry Packet5, xem Scheduler_DiagSnapshot) ------- */
static uint32_t diag_loop_max_cyc = 0U;
static uint8_t  diag_loop_max_task = 0U;
static uint32_t diag_tof_max_cyc = 0U;
static float    diag_gyro_sq = 0.0f;
static uint32_t diag_gyro_n = 0U;
static float    diag_accel_sq = 0.0f;
static uint32_t diag_accel_n = 0U;

static inline uint32_t diag_cycles(void)
{
    /* DWT cycle counter (180 MHz), dung chung voi timestamp mau IMU (timebase.h) */
    Timebase_Init();
    return Timebase_Cycles();
}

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

/* mode table moved from header to C file to avoid multiple-definition
   and circular-include problems. */
const ModeConfig_t mode_table[] = {
    [SYSTEM_MODE_SAFETY] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 0
    },
    [SYSTEM_MODE_FLIGHT] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 1,
        .enable_position = 1,
        .enable_motor_output = 1
    },
    [SYSTEM_MODE_IDLE] = {
        .enable_rate = 1,
        .enable_angle = 1,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 1
    },
    [SYSTEM_MODE_TEST] = {
        .enable_rate = 0,
        .enable_angle = 0,
        .enable_velocity = 0,
        .enable_position = 0,
        .enable_motor_output = 1
    }
};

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

static SystemMode_t mode = SYSTEM_MODE_SAFETY;
static const ModeConfig_t *cfg = &mode_table[SYSTEM_MODE_SAFETY];
/* = 1 khi khoi dong: bat buoc gat cong tac ve SAFETY truoc khi cho phep motor chay */
static uint8_t safety_rearm_required = 1U;
static uint8_t safety_rearm_allowed = 1U;
static uint8_t pid_active_last_tick = 0U;
static uint32_t gyro_read_tick = 0U;
static uint32_t gyro_pipeline_count = 0U;

static uint8_t on_ground = 1U;
static uint16_t airborne_ticks = 0U;

/* = 1 khi pin yeu (hoac chua do xong: LPF khoi dong tu 0 V) -> cam ARM */
static uint8_t vbat_low = 1U;

static FlightTuning_t flight_tuning = {
    .pid_enable_ratio    = PID_ENABLE_THRUST_RATIO,
    .landed_ratio        = LANDED_THRUST_RATIO,
    .ground_return_ratio = GROUND_RETURN_THRUST_RATIO,
    .airborne_confirm_ms = AIRBORNE_CONFIRM_MS,
    .tilt_comp_max       = TILT_COMP_MAX,
    .max_tilt_rad        = MAX_TILT_ANGLE_DEG * (float)M_PI / 180.0f,
};
static uint8_t flight_tuning_received = 0U;

static float clamp_range(float v, float lo, float hi)
{
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

const FlightTuning_t *Scheduler_GetFlightTuning(void)
{
    return &flight_tuning;
}

uint8_t Scheduler_FlightTuningReceived(void)
{
    return flight_tuning_received;
}

uint8_t Scheduler_SetFlightTuning(const FlightTuning_t *tuning)
{
    if (tuning == NULL)
        return 0U;

    FlightTuning_t t = *tuning;
    t.pid_enable_ratio    = clamp_range(t.pid_enable_ratio, 0.1f, 1.0f);
    t.landed_ratio        = clamp_range(t.landed_ratio, 0.2f, 1.2f);
    /* tre: nguong quay lai mat dat phai thap hon nguong cat canh */
    t.ground_return_ratio = clamp_range(t.ground_return_ratio, 0.1f, t.landed_ratio);
    if (t.airborne_confirm_ms > 3000U)
        t.airborne_confirm_ms = 3000U;
    t.tilt_comp_max       = clamp_range(t.tilt_comp_max, 1.0f, 1.5f);
    t.max_tilt_rad        = clamp_range(t.max_tilt_rad, 5.0f * (float)M_PI / 180.0f,
                                        45.0f * (float)M_PI / 180.0f);
    flight_tuning = t;
    flight_tuning_received = 1U;
    return 1U;
}

static float hover_thrust(const ControlSystem_t *sys)
{
    float gravity = (sys->sensor.imu.g_est > 0.1f)
        ? sys->sensor.imu.g_est
        : GRAVITY;
    return DRONE_MASS * gravity;
}

static uint8_t control_pid_enabled(const ControlSystem_t *sys)
{
    return (uint8_t)((mode != SYSTEM_MODE_TEST) &&
                     (cfg->enable_rate != 0U) &&
                     (sys->signals.thrust_sp >= flight_tuning.pid_enable_ratio * hover_thrust(sys)));
}

/* Luc day dua cho mixer: bu phan luc nang mat di khi nghieng (chi khi da bay).
 * Dung goc estimator (so voi phuong thang dung that, chua tru trim). */
static float tilt_compensated_thrust(const ControlSystem_t *sys)
{
    const float thrust = sys->signals.thrust_sp;
    if ((on_ground != 0U) || (flight_tuning.tilt_comp_max <= 1.0f))
        return thrust;

    const float c = cosf(sys->estimator.phi.angle) * cosf(sys->estimator.theta.angle);
    const float c_min = 1.0f / flight_tuning.tilt_comp_max;
    return thrust / ((c > c_min) ? c : c_min);
}

uint8_t Scheduler_IsOnGround(void)
{
    return on_ground;
}

SystemMode_t Scheduler_GetMode(void)
{
    return mode;
}

uint8_t Scheduler_IsVbatLow(void)
{
    return vbat_low;
}

/* Cap nhat co pin yeu, co tre: < MIN -> low, > MIN + HYST -> ok */
static void update_vbat_state(float vbat)
{
    if (vbat < VBAT_ARM_MIN)
        vbat_low = 1U;
    else if (vbat > (VBAT_ARM_MIN + VBAT_ARM_HYST))
        vbat_low = 0U;
}

/* Tren dat -> cat canh: thrust >= LANDED_THRUST_RATIO * m * g lien tuc AIRBORNE_CONFIRM_MS.
 * Dang bay -> tren dat: PID tat hoac thrust < GROUND_RETURN_THRUST_RATIO * m * g. */
static void update_ground_state(const ControlSystem_t *sys, uint8_t pid_active)
{
    const uint16_t confirm_ticks =
        (uint16_t)(((uint32_t)flight_tuning.airborne_confirm_ms * GYRO_UPDATE_HZ) / 1000U);
    const float ground_ratio = (on_ground != 0U) ? flight_tuning.landed_ratio
                                                 : flight_tuning.ground_return_ratio;

    if ((pid_active == 0U) ||
        (sys->signals.thrust_sp < ground_ratio * hover_thrust(sys)))
    {
        on_ground = 1U;
        airborne_ticks = 0U;
        return;
    }

    if ((on_ground != 0U) && (++airborne_ticks >= confirm_ticks))
        on_ground = 0U;
}

/* Tren dat: giu I = 0 (P, D van chay de giu drone thang khi tang ga) */
static void freeze_integrators(ControlSystem_t *sys)
{
    sys->rate_ctrl.p.integrator = 0.0f;
    sys->rate_ctrl.q.integrator = 0.0f;
    sys->rate_ctrl.r.integrator = 0.0f;
    sys->angle_ctrl.roll.integrator = 0.0f;
    sys->angle_ctrl.pitch.integrator = 0.0f;
    sys->angle_ctrl.yaw.integrator = 0.0f;
}

void Scheduler_ForceSafetyMode(uint8_t allow_rearm)
{
    PWM_MotorTest_Stop();
    mode = SYSTEM_MODE_SAFETY;
    cfg = &mode_table[SYSTEM_MODE_SAFETY];
    safety_rearm_required = 1U;
    safety_rearm_allowed = allow_rearm;
    pid_active_last_tick = 0U;
    gyro_read_tick = 0U;
    gyro_pipeline_count = 0U;
}

/* ---------------- Watchdog mau IMU ----------------
 * Rate loop, ESC_Output, NRF24_Send deu chay theo mau gyro (DMA I2C3). DMA ket
 * (va dap, sut ap cam bien giu SCL/SDA) -> tat ca dung, PWM giu gia tri cuoi
 * -> motor quay mai, mat telemetry, can dieu khien vo tac dung.
 *   > IMU_STALL_RECOVER_MS khong co mau: khoi phuc bus (moi IMU_RECOVER_RETRY_MS)
 *   > IMU_STALL_CUT_MS hoac cam bien mat cau hinh: tat motor + SAFETY (phai gat
 *     cong tac ve SAFETY roi moi ARM lai), van gui telemetry de PC thay. */
#define IMU_STALL_RECOVER_MS   15U    /* 12 mau 800 Hz */
#define IMU_STALL_CUT_MS       100U
#define IMU_RECOVER_RETRY_MS   50U
#define IMU_STALL_TELEM_MS     20U    /* gui telemetry thay rate loop khi ket */

volatile uint32_t g_imu_stall_cut_count = 0U;

static void imu_stall_cut_motors(ControlSystem_t *sys)
{
    Scheduler_ForceSafetyMode(1U);
    ESC_Force(&sys->signals.u_esc);
    ESC_Output(&sys->signals.u_esc);
    sys->signals.thrust_sp = 0.0f;
}

void Scheduler_ImuWatchdog(SchedulerContext_t *ctx)
{
    static uint8_t stalled = 0U;
    static uint8_t motors_cut = 0U;
    static uint32_t last_recover_ms = 0U;
    static uint32_t last_telem_ms = 0U;
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    const uint32_t age = IMU_MsSinceLastSample();
    const uint32_t now = HAL_GetTick();

    if (age < IMU_STALL_RECOVER_MS)
    {
        stalled = 0U;
        motors_cut = 0U;
        return;
    }

    if (stalled == 0U)
    {
        stalled = 1U;
        last_recover_ms = now - IMU_RECOVER_RETRY_MS;   /* thu ngay lan dau */
    }

    if ((now - last_recover_ms) >= IMU_RECOVER_RETRY_MS)
    {
        last_recover_ms = now;
        if ((IMU_BusRecover() != HAL_OK) && (motors_cut == 0U))
        {
            /* Cam bien da reset (mat cau hinh): mau doc duoc se sai -> khong bay tiep */
            motors_cut = 1U;
            g_imu_stall_cut_count++;
            imu_stall_cut_motors(sys);
        }
    }

    if ((motors_cut == 0U) && (IMU_MsSinceLastSample() >= IMU_STALL_CUT_MS))
    {
        motors_cut = 1U;
        g_imu_stall_cut_count++;
        imu_stall_cut_motors(sys);
    }

    if (motors_cut != 0U)
    {
        /* Giu motor tat (phong co cho nao xuat lai PWM) */
        ESC_Force(&sys->signals.u_esc);
        ESC_Output(&sys->signals.u_esc);
        if ((now - last_telem_ms) >= IMU_STALL_TELEM_MS)
        {
            last_telem_ms = now;
            NRF24_Send();
        }
    }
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
         diag_gyro_sq += dx * dx + dy * dy + dz * dz;
         diag_gyro_n++;
     }
     Estimator_Angle(&sys->state, &sys->estimator, GYRO_ANGLE);

    uint8_t pid_active = control_pid_enabled(sys);
    if (pid_active != pid_active_last_tick)
    {
        Rate_PID_Reset(&sys->rate_ctrl);
        Angle_PID_Reset(&sys->angle_ctrl);
        Torque_PID_Reset(&sys->signals.torque_pid);
        pid_active_last_tick = pid_active;
    }

    update_ground_state(sys, pid_active);
    if (on_ground != 0U)
        freeze_integrators(sys);

    if (mode == SYSTEM_MODE_SAFETY) {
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
        if ((mode == SYSTEM_MODE_TEST) && (PWM_MotorTest_Run(HAL_GetTick()) != 0U))
        {
            /* Test 1 motor tu PC: bo qua can ga, PWM da xuat trong PWM_MotorTest_Run */
        }
        else if (mode == SYSTEM_MODE_TEST)
        {
            float raw_thrust = sys->sensor.ibus.channel[2];
            sys->signals.u_esc.fl = raw_thrust;
            sys->signals.u_esc.fr = raw_thrust;
            sys->signals.u_esc.bl = raw_thrust;
            sys->signals.u_esc.br = raw_thrust;
            ESC_Output(&sys->signals.u_esc);
        }
        else if (control_pid_enabled(sys))
        {
            Controller_Rate_Loop(&sys->rate_ctrl, &sys->state,&sys->signals.torque_pid, &sys->signals.rate_sp);

            /* torque_total = PID + feedforward bu lech trong tam (tu PC) */
            const float thrust_mix = tilt_compensated_thrust(sys);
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

            if ((mode == SYSTEM_MODE_IDLE) || (mode == SYSTEM_MODE_FLIGHT))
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
            diag_accel_sq += dx * dx + dy * dy + dz * dz;
            diag_accel_n++;
        }
        sys->state.total_thrust = sys->signals.thrust_sp;
        Estimator_Angle(&sys->state, &sys->estimator, ACCEL_ANGLE);
        cfg = &mode_table[mode];
    }

    /* =====================================================
     *                   ANGLE LOOP 200Hz
     * ===================================================== */
    const uint8_t angle_tick = ((gyro_pipeline_count % (GYRO_UPDATE_HZ / ANGLE_LOOP_HZ)) == 0U);
    if (angle_tick)   /* do ca khi vong goc tat -> lan bat lai co dt dung */
        sys->state.dt_angle = loop_clock_dt(&clk_angle, t_sample, 1.0f / (float)ANGLE_LOOP_HZ);
    if (cfg->enable_angle &&
        control_pid_enabled(sys) &&
        angle_tick) {
        Controller_Angle_Loop(&sys->angle_ctrl, &sys->state, &sys->signals.angle_sp, &sys->signals.rate_sp);
    }
    else if (cfg->enable_angle && !control_pid_enabled(sys))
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
            (uint8_t)((mode == SYSTEM_MODE_FLIGHT) &&
                      (cfg->enable_velocity != 0U) &&
                      (on_ground == 0U) &&
                      (control_pid_enabled(sys) != 0U));
        /* Dang bay o IDLE/FLIGHT: thoat giu do cao thi chuyen muot ve ga tay */
        const uint8_t alt_airborne =
            (uint8_t)(((mode == SYSTEM_MODE_FLIGHT) || (mode == SYSTEM_MODE_IDLE)) &&
                      (on_ground == 0U) &&
                      (control_pid_enabled(sys) != 0U));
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
    if (cfg->enable_position && (gyro_pipeline_count % (GYRO_UPDATE_HZ / POSITION_LOOP_HZ)) == 0U) {

        
    }

    /* Process one calibration sample per gyro cycle after estimator updates. */
    Controller_ProcessResetCalibration(sys);
}

/* Battery voltage update handlers */
static void handle_vbat_half(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    ADC_GetVbat(&sys->sensor.battery, ADC_CHANNEL_VBAT_HALF);
    update_vbat_state(sys->sensor.battery);
}
static void handle_vbat_full(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    ADC_GetVbat(&sys->sensor.battery, ADC_CHANNEL_VBAT_FULL);
    update_vbat_state(sys->sensor.battery);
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
        if (requested_mode <= SYSTEM_MODE_RESERVED)
            requested_mode = SYSTEM_MODE_SAFETY;
        /* Chua nhan offset accel tu PC (khoi dong / reset sensor): cam bay */
        if ((requested_mode == SYSTEM_MODE_FLIGHT) && (AccelOffset_IsValid() == 0U))
            requested_mode = SYSTEM_MODE_SAFETY;
        /* Chua nhan PID Rate+Angle tu PC tu khi khoi dong (vd vua cam lai STM32):
         * PID mac dinh firmware = 0 -> cam VAO IDLE / FLIGHT tu BAT KY mode nao
         * (truoc chi chan tu SAFETY nen gat cong tac qua TEST roi sang IDLE van lot).
         * Dang o IDLE / FLIGHT roi thi khong cat (khong xay ra vi co chi mat khi MCU
         * reset, luc do mode da ve SAFETY). TEST (thu motor) van cho phep. */
        if ((NRF24_IsRateAnglePidReceived() == 0U) &&
            ((requested_mode == SYSTEM_MODE_IDLE) || (requested_mode == SYSTEM_MODE_FLIGHT)) &&
            (mode != SYSTEM_MODE_IDLE) && (mode != SYSTEM_MODE_FLIGHT))
            requested_mode = SYSTEM_MODE_SAFETY;
        /* Pin yeu: khong cho ARM bat ky mode nao tu SAFETY. Da ARM roi thi
         * khong cat giua chung (tranh roi khi sut ap luc tai nang). */
        if ((vbat_low != 0U) && (mode == SYSTEM_MODE_SAFETY))
            requested_mode = SYSTEM_MODE_SAFETY;

        SystemMode_t previous_mode = mode;
        if (safety_rearm_required != 0U)
        {
            if ((safety_rearm_allowed != 0U) &&
                (requested_mode == SYSTEM_MODE_SAFETY))
                safety_rearm_required = 0U;
            mode = SYSTEM_MODE_SAFETY;
        }
        else
        {
            mode = requested_mode;
        }

        if (mode != previous_mode)
        {
            Rate_PID_Reset(&sys->rate_ctrl);
            Angle_PID_Reset(&sys->angle_ctrl);
            Torque_PID_Reset(&sys->signals.torque_pid);
            sys->signals.rate_sp.p = 0.0f;
            sys->signals.rate_sp.q = 0.0f;
            sys->signals.rate_sp.r = 0.0f;
        }

        /* Test motor chi hop le trong TEST: gat cong tac ra la tat ngay */
        if (mode != SYSTEM_MODE_TEST)
            PWM_MotorTest_Stop();

        cfg = &mode_table[mode];
        Receiver_Mapping(&sys->sensor, &sys->signals, mode);
    }
}

/* GPS: parse byte moi tu USART1, NAV-PVT -> sys->sensor.gps */
static void handle_gps(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (GPS_Process(&sys->sensor.gps) != 0U)
        GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(mode >= SYSTEM_MODE_TEST));
}

/* Read TOF sensor if enabled */
static void handle_tof(SchedulerContext_t *ctx) {
    ControlSystem_t *sys = (ControlSystem_t *)ctx->sys;
    if (tof_enabled) {
        const uint32_t c0 = diag_cycles();
        uint8_t sample_valid = TOF_distance(&tof_last_distance_mm);
        const uint32_t dc = DWT->CYCCNT - c0;
        if (dc > diag_tof_max_cyc)
            diag_tof_max_cyc = dc;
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
    (void)TOF_Watchdog(HAL_GetTick(), (uint8_t)(mode == SYSTEM_MODE_SAFETY));
    /* 10 Hz: du phong timeout test motor neu vong gyro ngung chay (IMU loi) */
    if ((PWM_MotorTest_IsActive() != 0U) &&
        ((mode != SYSTEM_MODE_TEST) || (PWM_MotorTest_Run(HAL_GetTick()) == 0U)))
        PWM_MotorTest_Stop();
    /* 10 Hz: phat hien mat goi GPS (khong co NAV-PVT moi thi handle_gps khong chay) */
    GpsNav_Update(&sys->gps_nav, &sys->sensor.gps, (uint8_t)(mode >= SYSTEM_MODE_TEST));
    /* 10 Hz: gui cau hinh GPS tu PC (lenh 'GC'), chi khi SAFETY (TX blocking ~3 ms) */
    GPS_ServiceConfig((uint8_t)(mode == SYSTEM_MODE_SAFETY));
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

/* ---------------- Chan doan (telemetry Packet5) ---------------- */
static uint16_t diag_cyc_to_us(uint32_t cyc)
{
    const uint32_t us = cyc / (SystemCoreClock / 1000000U);
    return (uint16_t)((us > 65535U) ? 65535U : us);
}

void Scheduler_DiagSnapshot(SchedulerDiag_t *out)
{
    out->loop_max_us = diag_cyc_to_us(diag_loop_max_cyc);
    out->loop_max_task = diag_loop_max_task;
    out->tof_read_max_us = diag_cyc_to_us(diag_tof_max_cyc);
    out->gyro_vib_rms = (diag_gyro_n > 0U) ? sqrtf(diag_gyro_sq / (float)diag_gyro_n) : 0.0f;
    out->accel_vib_rms = (diag_accel_n > 0U) ? sqrtf(diag_accel_sq / (float)diag_accel_n) : 0.0f;

    diag_loop_max_cyc = 0U;
    diag_tof_max_cyc = 0U;
    diag_gyro_sq = 0.0f;
    diag_gyro_n = 0U;
    diag_accel_sq = 0.0f;
    diag_accel_n = 0U;
}

/* ---------------- Scheduler runner ---------------- */
void Scheduler_RunTasks(uint32_t *pending_flags, SchedulerContext_t *ctx) {
    for (const SchedulerTask_t *t = scheduler_tasks;
         t < scheduler_tasks + num_scheduler_tasks; ++t) {
        if (*pending_flags & t->flag) {
            *pending_flags &= ~t->flag;
            const uint32_t c0 = diag_cycles();
            t->handler(ctx);
            const uint32_t dc = DWT->CYCCNT - c0;
            if (dc > diag_loop_max_cyc)
            {
                diag_loop_max_cyc = dc;
                diag_loop_max_task = (uint8_t)(t - scheduler_tasks);
            }
        }
    }
}