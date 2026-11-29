#ifndef CONTROL_SYSTEM_H
#define CONTROL_SYSTEM_H

#include <math.h>
#include "IMU/imu.h"
#include "IMU/accel_offset.h"
#include "Receiver/receiver.h"
#include "GPS/gps.h"
#include "gps_nav.h"
#include "system_mode.h"
/* =========================================================
 * Quadcopter Physical Parameters
 * ========================================================= */

/* ================= Geometry ================= */
#define ARM_LENGTH              0.215f      // Distance from CoG to each motor (m)

/* ================= Mass & Gravity ================= */
#define DRONE_MASS              1.58f       // kg
#define GRAVITY                 9.807f      // m/s^2

/* ================= Inertia Matrix (kg·m^2) ================= */
#define Jxx                     0.01438644f     // Moment of inertia around X axis
#define Jyy                     0.01518077f     // Moment of inertia around Y axis
#define Jzz                     0.02827181f     // Moment of inertia around Z axis

/* ================= Aerodynamic Coefficients ================= */
/* Thrust model: F = KF * omega^2 */
#define KF                      1.22e-5f    // N / (rad/s)^2

/* Drag torque model: Tau_z = KM * omega^2 */
#define KM                      1.05e-7f     // N·m / (rad/s)^2

/* ================= Motor Characteristics ================= */
#define MOTOR_COUNT             4
#define MOTOR_THRUST_MAX_N      10.6f       // 1 motor at PWM100 (N)
#define THRUST_HEADROOM         0.8f        // Use 80% max thrust for control authority

/* ================= Motor Speed Limits ================= */
#define W_MIN                   0.0f        // rad/s
#define W_MAX                   1200.0f      // rad/s (adjust to your motor)

/* ================= PWM / Duty Limits ================= */
#define DUTY_MIN                0.0f
#define DUTY_MAX                1.0f

/* ================= Battery Protection ================= */
#define VBAT_MIN                10.5f        // Avoid division by zero
/* Duoi nguong nay: cam ARM (giu SAFETY). Tre de khong nhay trang thai quanh nguong. */
#define VBAT_ARM_MIN            10.9f
#define VBAT_ARM_HYST           0.1f

/* ================= Motor Inverse Model ================= */
#define A_COEFF                 4.715248338627949e-06
#define B_COEFF                 0.007846454313235452
#define C_COEFF                 0.001f
/* ============================================================
 *                     SENSOR STRUCTURE
 *   (Main ghi trực tiếp dữ liệu cảm biến vào đây)
 * ============================================================ */
#define GYRO_ANGLE 1
#define ACCEL_ANGLE 2
#define MAG_ANGLE 3
/* ================= PID Parameters ================= */
#define ROLL_KP                 0.0f
#define ROLL_KI                 0.0f
#define ROLL_KD                 0.0f

#define PITCH_KP                0.0f
#define PITCH_KI                0.0f
#define PITCH_KD                0.0f

#define YAW_KP                  0.0f
#define YAW_KI                  0.0f
#define YAW_KD                  0.0f

#define P_KP                    0.0f
#define P_KI                    0.0f
#define P_KD                    0.0f

#define Q_KP                    0.0f
#define Q_KI                    0.0f
#define Q_KD                    0.0f

#define R_KP                    0.0f
#define R_KI                    0.0f
#define R_KD                    0.0f
/* ================= PID ================= */
typedef struct {

    IMU_Data_t imu;
    Baro_Data_t baro;
    IBUS_ChannelData ibus;
    GPS_Data_t gps;

    float battery;
    long  distance;

} DroneSensor_t;

/* ============================================================
 *                      BASIC VECTOR
 * ============================================================ */

typedef struct {
    float x;
    float y;
    float z;
} Vec3f_t;

/* ============================================================
 *                  ATTITUDE ESTIMATOR
 * ============================================================ */

typedef struct {
    float alpha;
    float dt;
    float angle;
    float bias;          /* [rad/s] bias goc-rate hoc online (tru o buoc predict) */
    float accel_weight;  /* [0..1] trong so tin accel o lan correct gan nhat (debug) */
} ComplementaryFilter_t;

typedef struct {
    ComplementaryFilter_t phi;
    ComplementaryFilter_t theta;
    ComplementaryFilter_t psi;

    /* Pha "settle" sau khi tiep dat: keo goc ve accel nhanh, khoa hoc bias */
    uint8_t  was_in_flight;
    uint8_t  settle_active;
    uint16_t settle_ticks;     /* so lan correct accel tu luc tiep dat */
    uint16_t settle_ok_ticks;  /* so lan lien tiep sai so goc da nho */
} AttitudeEstimator_t;
/* ============================================================
 *                  LOW-PASS FILTER
 * ============================================================ */

 typedef struct {
    float cutoff_freq;
    float dt;
    float alpha;
    float d1;
} FirstOrderLPF_t;

typedef struct {
    float cutoff_freq;
    float dt;
    float b0, b1,b2;
    float a1, a2;
    float d1, d2;
} SecondOrderLPF_t;

typedef struct {
    FirstOrderLPF_t ax;
    FirstOrderLPF_t ay;
    FirstOrderLPF_t az;
} AccelLPF_t;

typedef struct {
    SecondOrderLPF_t p;
    SecondOrderLPF_t q;
    SecondOrderLPF_t r;
} GyroLPF_t;

typedef struct {
    FirstOrderLPF_t mx;
    FirstOrderLPF_t my;
    FirstOrderLPF_t mz;
} MagLPF_t;

/* ============================================================
 *                      PID
 * ============================================================ */

typedef struct {
    float kp;
    float ki;
    float kd;

    float integrator;
    float prev_error;
    float prev_measurement;
    float filtered_derivative;
    uint8_t derivative_initialized;

    float out_min;
    float out_max;
} PID_t;

/* ============================================================
 *                      COMMANDS
 * ============================================================ */

typedef struct {
    float roll;
    float pitch;
    float yaw;
} AngleSetpoint_t;

typedef struct {
    float p;  // [rad/s]
    float q;  // [rad/s]
    float r;  // [rad/s]
} RateSetpoint_t;

typedef struct {
    float vx;
    float vy;
    float vz;
} VelocitySetpoint_t;

typedef struct {
    float x;
    float y;
    float z;
} PositionSetpoint_t;

typedef struct {
    float tau_x;
    float tau_y;
    float tau_z;
} Torque_t;

typedef struct {
    float fl;
    float fr;
    float bl;
    float br;
} MotorCommand_t;

/* ============================================================
 *                      CONTROLLERS
 * ============================================================ */

typedef struct {
    PID_t roll;
    PID_t pitch;
    PID_t yaw;
} AngleController_t;

typedef struct {
    PID_t p;
    PID_t q;
    PID_t r;
} RateController_t;

typedef struct {
    PID_t vx;
    PID_t vy;
    PID_t vz;
} VelocityController_t;

typedef struct {
    PID_t x;
    PID_t y;
    PID_t z;
} PositionController_t;

typedef struct {
    float tau_x;
    float tau_y;
    float tau_z;
} FeedForward_t;

/* ============================================================
 *                      INERTIA
 * ============================================================ */

typedef struct {
    float Jx;
    float Jy;
    float Jz;
} Inertia_t;

/* ============================================================
 *                  CONTROL SIGNAL PIPELINE
 * ============================================================ */

typedef struct {

    AngleSetpoint_t angle_sp;
    RateSetpoint_t  rate_sp;
    VelocitySetpoint_t velocity_sp;
    PositionSetpoint_t position_sp;

    Torque_t torque_pid;
    Torque_t torque_ff;
    Torque_t torque_total;

    float thrust_sp;          /* [N] luc day cuoi cung dua vao mixer */
    float thrust_manual;      /* [N] luc day tu can ga (chua qua giu do cao) */
    float throttle_stick;     /* [0..1] can ga tho (CH3) */
    uint8_t alt_hold_active;  /* 1 = thrust_sp do vong giu do cao tinh */

    MotorCommand_t motor_desired;
    MotorCommand_t u_esc;

} ControlSignals_t;
/* ============================================================
 *                      DRONE STATE
 *      Full 6DOF physical state of the vehicle
 * ============================================================ */

typedef struct
{
    /* =========================
     * ORIENTATION
     * ========================= */

    Vec3f_t euler;          // [rad]  roll (φ), pitch (θ), yaw (ψ)
    Vec3f_t euler_offset;   // [rad]  offset added after complementary filter

    /* =========================
     * ANGULAR MOTION
     * ========================= */

    Vec3f_t omega_body;     // [rad/s] body rates (p, q, r)
    Vec3f_t rate_offset;    // [rad/s] gyro rate bias removed from omega_body
    Vec3f_t omega_world;    // [rad/s] euler angle rates (φ̇, θ̇, ψ̇)

    /* =========================
     * TRANSLATIONAL MOTION
     * ========================= */

    Vec3f_t position;       // [m]    world position (x, y, z)
    Vec3f_t velocity;       // [m/s]  world velocity

    /* =========================
     * ACCELERATION
     * ========================= */

    Vec3f_t accel_body;     // [m/s²] bias-corrected accel (IMU frame)
    Vec3f_t accel_offset;   // [m/s²] static accelerometer bias removed from accel_body
    Vec3f_t accel_world;    // [m/s²] gravity-compensated world accel
    /* Estimated gravity magnitude used for compensation (m/s^2) */
    float gravity_est;

    /* =========================
     * MAGNETOMETER
     * ========================= */
    Vec3f_t mag;            // [uT]   magnetometer readings
    
    /* =========================
     * HEIGHT
     * ========================= */
    float baro_altitude;    // [m]    barometric altitude
    float lazer_altitude;   // [m]    laser rangefinder altitude

    /* =========================
     * CONTROL-RELATED
     * ========================= */

    float total_thrust;     // [N] total thrust produced by motors

    /* =========================
     * TIMING [s]
     * dt THAT giua 2 lan chay, do bang timestamp mau IMU (IMU_Data_t.t_cyc,
     * DWT CYCCNT). Gyro pipeline dat truoc khi goi tung buoc; = dt danh dinh
     * khi khong mat mau. Dung cho TICH PHAN (CF predict, PID, uoc luong do cao,
     * setpoint). Bo loc LPF van dung dt danh dinh (thiet ke cho lay mau deu).
     * 0 (sau memset) -> ham dung dt danh dinh.
     * ========================= */
    float dt_gyro;          // giua 2 mau gyro      (danh dinh 1/GYRO_UPDATE_HZ)
    float dt_accel;         // giua 2 mau accel     (1/ACCEL_UPDATE_HZ)
    float dt_rate;          // giua 2 lan rate loop (1/RATE_LOOP_HZ)
    float dt_angle;         // giua 2 lan angle loop (1/ANGLE_LOOP_HZ)
    float dt_velocity;      // giua 2 lan velocity loop (1/VELOCITY_LOOP_HZ)

} DroneState_t;

typedef struct {
    uint8_t angle_active;
    uint8_t rate_active;
    uint16_t angle_count;
    uint16_t rate_count;
    float angle_sum_x;
    float angle_sum_y;
    float angle_accel_sum_x;
    float angle_accel_sum_y;
    float angle_accel_sum_x_raw;
    float angle_accel_sum_y_raw;
    float angle_accel_sum_z_raw;
    float rate_sum_p;
    float rate_sum_q;
    float rate_sum_r;
} ResetCalibration_t;

/* ============================================================
 *                  ALTITUDE ESTIMATOR / HOLD
 *   Truc z HUONG LEN (accel_world.z = gia toc len, da tru g).
 *   h = do cao so voi mat dat ben duoi (TOF), baro dung du phong.
 * ============================================================ */

/* ---- Uoc luong (complementary bac 3: h, v, bias accel) ---- */
/* Hang so thoi gian khi sua bang TOF. 2 s: v chu yeu tu accel (da dung trong 2 lan
 * TOF sai 23/11), TOF chi sua troi cham. 1 s cu -> TOF sai keo ca h lan v theo. */
#define ALT_EST_TAU_TOF_S        2.0f
#define ALT_EST_TAU_BARO_S       2.5f    /* sua bang baro (nhieu hon -> cham hon) */
#define ALT_EST_ACCEL_LIMIT      15.0f   /* [m/s^2] kep accel_world.z (va dap) */
#define ALT_EST_BIAS_MAX         1.0f    /* [m/s^2] kep bias accel z hoc duoc */

#define ALT_TOF_MIN_MM           20L     /* duoi nguong nay TOF khong tin duoc */
#define ALT_TOF_MAX_MM           3000L   /* VL53L3CX long range ~3 m (tuy mat san) */
#define ALT_TOF_MIN_COS          0.906f  /* chi dung TOF khi nghieng < ~25 deg */
#define ALT_TOF_TIMEOUT_MS       500U    /* khong co mau TOF tot -> chuyen baro */
/* Cong loc TOF: mau lech khoi h uoc luong qua (GATE + GROW * thoi gian tu mau tot
 * cuoi) bi loai (gai, do nham tuong/vat khac, TOF "dung" sai trong khi drone dang ha) */
#define ALT_TOF_GATE_M           0.15f
#define ALT_TOF_GATE_GROW_M_S    0.5f
/* Chap nhan muc TOF moi (doi dia hinh / estimator troi) chi khi cac mau bi loai lien
 * tiep di chuyen DUNG theo van toc uoc luong tu accel: |doc TOF - v| < TOL */
#define ALT_TOF_SLOPE_TOL_M_S    0.3f
#define ALT_TOF_JUMP_CONFIRM     3U      /* so cap mau nhat quan de chap nhan muc moi */
/* TOF bi loai lien tuc lau hon nguong nay ma cac mau van lien mach voi nhau
 * (buoc nhay giua 2 mau <= ALT_TOF_STEP_MAX_M) -> coi estimator da troi (vd accel
 * lech do rung) va neo lai theo TOF, v = 0. Tranh khoa TOF vinh vien (loi h = -32 m). */
#define ALT_TOF_REANCHOR_MS      600U
#define ALT_TOF_STEP_MAX_M       0.15f
/* Kiem tra hop ly: h duoi mat dat hoac |v| qua lon -> estimator hong, neo lai */
#define ALT_EST_H_MIN_M          (-0.5f)
#define ALT_EST_V_MAX_M_S        4.0f

#define ALT_BARO_READY_TICKS     200U    /* ~2 s o 100 Hz cho LPF baro on dinh */
#define ALT_BARO_OFFSET_ALPHA    0.01f   /* bam offset baro theo TOF (~1 s) */

/* ---- Vong giu do cao (chi trong SYSTEM_MODE_FLIGHT, khi da bay) ---- */
#define ALT_POS_KP               1.0f    /* [1/s]     sai so do cao -> vz_sp */
#define ALT_VEL_KP               3.0f    /* [1/s]     sai so vz -> gia toc */
#define ALT_VEL_KI               1.0f    /* [1/s^2]   bu sai lech luc day hover */
#define ALT_VEL_KD               0.0f
#define ALT_VZ_MAX               0.6f    /* [m/s]     gioi han toc do len/xuong */
#define ALT_ACC_MAX              3.0f    /* [m/s^2]   gioi han gia toc lenh */
#define ALT_CLIMB_RATE_MAX       0.5f    /* [m/s]     can ga het len */
#define ALT_DESCEND_RATE_MAX     0.4f    /* [m/s]     can ga het xuong */
#define ALT_STICK_CENTER         0.5f    /* (mac dinh) can ga giua = giu do cao */
/* Luc vao giu do cao, vi tri can ga hien tai duoc chot lam "giua" (kep trong
 * khoang nay) -> can de yen o muc hover ga tay thi giu, +-DEADBAND quanh do */
#define ALT_STICK_CENTER_MIN     0.35f
#define ALT_STICK_CENTER_MAX     0.65f
#define ALT_STICK_DEADBAND       0.1f    /* +-0.1 quanh giua = giu do cao */
#define ALT_STICK_CUT            0.08f   /* keo ga sat day -> thoat giu do cao */
#define ALT_SP_LEASH_M           0.5f    /* setpoint khong cach h qua 0.5 m */
#define ALT_THRUST_MIN_RATIO     0.6f    /* * m*g (> GROUND_RETURN_THRUST_RATIO) */
#define ALT_THRUST_MAX_RATIO     1.6f    /* * m*g */
/* Chi BAT giu do cao khi h >= nguong nay: o FLIGHT co the cat canh bang ga tay,
 * qua nguong thi tu giu (khong giu sat dat trong vung ground effect) */
#define ALT_ENGAGE_MIN_H_M       0.35f
/* Luc vao giu do cao: chuyen muot tu luc day ga tay sang luc day vong do cao */
#define ALT_ENGAGE_BLEND_S       0.5f
/* Luc vao giu do cao drone van dang len/xuong: dat setpoint truoc mat theo van toc
 * (h + v * LEAD, kep +-LEAD_MAX) de ham lai thay vi vot lo roi keo nguoc */
#define ALT_ENGAGE_LEAD_S        0.5f
#define ALT_ENGAGE_LEAD_MAX_M    0.3f
/* Thoat giu do cao khi dang bay (gat ve IDLE, mat uoc luong do cao): chuyen muot
 * ve ga tay trong ALT_RELEASE_S thay vi nhay ngay (can ga 0.6 = 1.5 m*g -> vot len).
 * Keo ga sat day (< ALT_STICK_CUT) van cat ngay. */
#define ALT_RELEASE_S            1.0f

typedef enum {
    ALT_SRC_NONE = 0U,
    ALT_SRC_TOF  = 1U,
    ALT_SRC_BARO = 2U,
} AltSource_t;

typedef struct {
    float h;                 /* [m]   do cao uoc luong */
    float v;                 /* [m/s] van toc dung (len +) */
    float accel_bias;        /* [m/s^2] bias accel_world.z */
    uint8_t initialized;
    uint8_t valid;           /* 1 = dung duoc cho vong giu do cao */
    uint8_t source;          /* AltSource_t dang sua estimator */

    uint16_t tof_last_seq;
    uint32_t tof_last_ms;    /* lan cuoi mau TOF duoc chap nhan */
    uint8_t  tof_reject_count;
    uint8_t  tof_rejected;   /* 1 = mau TOF cuoi bi loai (ngoai cong) */
    float    tof_rej_h;      /* [m] mau TOF bi loai truoc do */
    uint32_t tof_rej_ms;
    uint32_t tof_rej_start_ms; /* bat dau chuoi mau bi loai lien tiep */
    uint32_t tof_height_ms;  /* thoi diem mau TOF hop le cuoi (ke ca bi loai) */
    uint8_t  reanchor_count; /* so lan neo lai do estimator troi (mod 256) */
    float    tof_height;     /* [m] mau TOF cuoi (da bu nghieng) */
    /* Phan sua tu mau TOF duoc rai deu den mau sau (khong sua 1 cuc -> thrust
     * khong bi giat theo nhip TOF) */
    float    corr_err;       /* [m] sai so mau TOF cuoi */
    float    corr_left_s;    /* [s] thoi gian sua con lai */

    float    baro_height;    /* [m] do cao khi ap (so voi muc nuoc bien) */
    float    baro_offset;    /* h = baro_height + baro_offset */
    uint8_t  baro_offset_valid;
    uint16_t baro_ready_ticks;

    float reset_delta;       /* [m] buoc nhay dia hinh chua bao cho vong giu */
} AltitudeEstimator_t;

typedef struct {
    uint8_t engaged;
    float   hover_thrust;    /* [N] luc day hover = m*g (KF da hieu chinh) */
    float   thrust_engage;   /* [N] luc day ga tay luc vao giu do cao */
    float   blend;           /* 0..1: tron thrust_engage -> lenh vong do cao */
    uint8_t releasing;       /* 1 = dang chuyen muot ve ga tay */
    float   release_t;       /* [s] da chuyen duoc bao lau */
    float   thrust_release;  /* [N] luc day luc bat dau thoat */
    float   stick_center;    /* can ga "giua" chot luc vao giu do cao */
} AltHold_t;
/* ============================================================
 *                      MAIN CONTROL SYSTEM
 * ============================================================ */

typedef struct ControlSystem_t {

    /* === Raw sensor input === */
    DroneSensor_t sensor;
    DroneState_t state;
    /*=== Low-pass Filters === */
    AccelLPF_t accel_lpf;
    GyroLPF_t gyro_lpf;
    MagLPF_t mag_lpf;
    FirstOrderLPF_t baro_lpf;
    /* === Estimation result === */
    AttitudeEstimator_t estimator;
    Vec3f_t attitude;     // roll pitch yaw (deg)
    Vec3f_t rates;        // p q r (deg/s)
    GpsNav_t gps_nav;     // tinh trang GPS + home + vi tri N/E (gps_nav.h)

    /* === Controllers === */
    AngleController_t angle_ctrl;
    RateController_t  rate_ctrl;
    VelocityController_t velocity_ctrl;
    PositionController_t position_ctrl;

    Inertia_t inertia;
    FeedForward_t feedforward;

    /* === Control signals === */
    ControlSignals_t signals;

    /* === Runtime reset/calibration state === */
    ResetCalibration_t reset_calib;

    /* === Altitude === */
    AltitudeEstimator_t alt_est;
    AltHold_t alt_hold;

} ControlSystem_t;

/* ============================================================
 *                      API
 * ============================================================ */

/* --- Complementary Filter --- */
void Controller_Init(ControlSystem_t *sys);
void Gyro_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator,GyroLPF_t *gyro_lpf);
void Accel_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, AccelLPF_t *accel_lpf);
void Mag_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, MagLPF_t *mag_lpf);
void Barometer_LPF(DroneSensor_t *sensor,DroneState_t *state, AttitudeEstimator_t *estimator, FirstOrderLPF_t *baro_lpf);
/* --- Sensor --- */
void Receiver_Mapping(DroneSensor_t *sensor, ControlSignals_t *signals, SystemMode_t mode);
void ESC_Force(MotorCommand_t *u_esc);
/* --- Estimator --- */
void Estimator_Angle(DroneState_t *state, AttitudeEstimator_t *estimator,uint8_t TYPE);
void Convert_BodyToWorld(DroneState_t *state);
void ESC_Output(MotorCommand_t *u_esc);
void Motor_Inverse_Model(MotorCommand_t *motor_desired,MotorCommand_t *u_esc,float Vbat);
void Motor_Mixer(Torque_t *torque_total, float thrust_sp, MotorCommand_t *motor_desired);
void Rate_PID_Reset(RateController_t *rctrl);
void Angle_PID_Reset(AngleController_t *actrl);
void Torque_PID_Reset(Torque_t *torque_pid);
void Controller_RequestAngleReset(ControlSystem_t *sys);
void Controller_RequestRateReset(ControlSystem_t *sys);
void Controller_ProcessResetCalibration(ControlSystem_t *sys);
/* Offset accel + trim level tu PC. capture_trim = 1: lay goc trung binh cua
 * lan reset goc tiep theo lam trim (ke mat phang motor nam ngang truoc). */
/* Tham so bo loc chinh online tu PC (RX_FILTER_TUNING_MAGIC). Giu qua reset
 * sensor (Controller_Init dung lai), ve mac dinh khi tat nguon. */
typedef struct {
    float gyro_cutoff_hz;    /* LPF bac 2 gyro, chay GYRO_UPDATE_HZ */
    float accel_cutoff_hz;   /* LPF bac 1 accel, chay ACCEL_UPDATE_HZ */
    float cf_alpha_ground;   /* complementary filter khi tren dat */
    float cf_alpha_flight;   /* complementary filter khi bay */
    /* 0 = khi bay chi dung gyro (w accel = 0), 1 = dung accel voi cf_alpha_flight.
     * Hover: accel do luc day doc truc body -> khong thay nghieng that. */
    uint8_t accel_in_flight;

    /* ---- Uoc luong goc (Estimator_Angle), chinh online cung goi 'LF' ----
     * Trong so tin accel w = w_norm * w_rate (* w_angle khi bay), Gauss mem */
    float norm_sigma_m_s2;      /* w_norm : sigma cua | |a| - g | */
    float rate_sigma_rad_s;     /* w_rate : sigma cua |omega| */
    float angle_sigma_rad;      /* w_angle: sigma cua |goc accel - goc CF| (khi bay) */
    float flight_thrust_ratio;  /* thrust > ratio * m g -> CF coi la dang bay */
    uint8_t thrust_az_comp;     /* 1 = tru (T - mg)/m khoi az khi T > mg */
    /* Settle sau tiep dat: alpha nhanh keo goc ve accel */
    float settle_alpha;
    float settle_done_err_rad;  /* |e| < nguong lien tuc settle_done_ticks -> xong */
    uint16_t settle_done_ticks; /* don vi: lan correct accel (ACCEL_UPDATE_HZ) */
    uint16_t settle_max_ticks;  /* 0 = tat settle */
    /* Hoc bias gyro online (thanh phan I cua CF) */
    uint8_t bias_enable;        /* 0 = tat han, bias giu = 0 */
    uint8_t bias_learn_in_flight;
    float bias_ki_gain;         /* Ki = gain * (kp/2)^2 */
    /* Vong angle: |sai so| <= deadband -> rate_sp = 0, xoa I */
    float angle_deadband_rad;
    /* 1 = bu nhiet gyro/accel theo nhiet do chip BMX160 (TEMP_COMP_*) */
    uint8_t temp_comp;
} FilterTuning_t;

/* values[5] cua goi RX_FILTER_TUNING_MAGIC */
#define FILTER_FLAG_ACCEL_IN_FLIGHT     0x0001U
#define FILTER_ACCEL_IN_FLIGHT_DEFAULT  0U

/* values[6] = FILTER_EXT_MARKER -> values[7..17] la tham so uoc luong goc
 * (rf24.h). PC cu khong gui marker -> giu nguyen gia tri hien tai. */
#define FILTER_EXT_MARKER               0x4145U   /* 'AE' */
/* values[15] (flags uoc luong goc) */
#define FILTER_EXT_FLAG_BIAS_ENABLE     0x0001U
#define FILTER_EXT_FLAG_BIAS_IN_FLIGHT  0x0002U
#define FILTER_EXT_FLAG_THRUST_AZ_COMP  0x0004U
#define FILTER_EXT_FLAG_TEMP_COMP       0x0008U

/* ---- Bu nhiet IMU (Controller_ApplyTempComp) ----
 * Do 29/11/2026 (say nong 31 -> 48 C roi de nguoi, khong tre, tuyen tinh):
 * x_bu = x - k * (T - TEMP_COMP_T0_C), T = nhiet do chip BMX160 (loc).
 * He so theo truc than FRD dung nhu sensor.imu (sau anh xa truc, truoc LPF).
 * Bu ve T0 co dinh -> rate_offset, offset accel, trim, bias hoc duoc deu nam
 * trong mien "da quy ve T0" nen tu dung o moi nhiet do. Doi T0 / bat tat bu
 * -> nen reset sensor + calib offset/trim lai.
 * Bao cao: d:/TAI_LIEU/doan1/02_Report/IMU/03_temperature */
#define TEMP_COMP_ENABLE_DEFAULT        1U
#define TEMP_COMP_T0_C                  30.0f
#define TEMP_COMP_GX_RAD_S_PER_C        (-0.0139f * (float)M_PI / 180.0f)
#define TEMP_COMP_GY_RAD_S_PER_C        (-0.0057f * (float)M_PI / 180.0f)
#define TEMP_COMP_GZ_RAD_S_PER_C        (-0.0020f * (float)M_PI / 180.0f)
#define TEMP_COMP_AX_M_S2_PER_C         (+0.01762f)   /* +1.80 mg/C */
#define TEMP_COMP_AY_M_S2_PER_C         (+0.00419f)   /* +0.43 mg/C */
#define TEMP_COMP_AZ_M_S2_PER_C         (0.0f)        /* ~0 (do: -0.04 mg/C) */
#define TEMP_COMP_T_MIN_C               (-20.0f)      /* ngoai khoang -> bo mau nhiet */
#define TEMP_COMP_T_MAX_C               (85.0f)
#define TEMP_COMP_T_LPF_K               0.3f          /* moi lan co nhiet moi (~1.4 Hz) */
#define CALIB_TCOMP_WAIT_SAMPLES        1600U         /* calib cho nhiet chip toi da 2 s (800 Hz) */

/* Mac dinh uoc luong goc (= gia tri hang so truoc day, rieng bias: TAT) */
#define ANGLE_EST_NORM_SIGMA_DEFAULT        0.5f    /* m/s^2 */
#define ANGLE_EST_RATE_SIGMA_DEFAULT        1.0f    /* rad/s (~57 deg/s) */
#define ANGLE_EST_ANGLE_SIGMA_DEFAULT       (10.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_FLIGHT_RATIO_DEFAULT      0.5f
#define ANGLE_EST_THRUST_AZ_COMP_DEFAULT    1U
#define ANGLE_EST_SETTLE_ALPHA_DEFAULT      0.95f
#define ANGLE_EST_SETTLE_ERR_DEFAULT        (1.0f * (float)M_PI / 180.0f)
#define ANGLE_EST_SETTLE_DONE_MS_DEFAULT    250U
#define ANGLE_EST_SETTLE_MAX_MS_DEFAULT     2000U
#define ANGLE_EST_BIAS_ENABLE_DEFAULT       0U      /* tam tat hoc bias */
#define ANGLE_EST_BIAS_IN_FLIGHT_DEFAULT    0U
#define ANGLE_EST_BIAS_KI_GAIN_DEFAULT      1.0f
#define ANGLE_EST_DEADBAND_DEFAULT          0.0f    /* rad */

#define FILTER_GYRO_CUTOFF_HZ_DEFAULT   30.0f
#define FILTER_ACCEL_CUTOFF_HZ_DEFAULT  5.0f
#define FILTER_CF_ALPHA_GROUND_DEFAULT  0.9975f
/* Khi bay, accel chi do luc day doc truc Z body (ax, ay ~ 0) nen goc accel
 * luon ~0 du drone dang nghieng that -> giam manh trong so accel khi bay */
#define FILTER_CF_ALPHA_FLIGHT_DEFAULT  0.99975f

/* Kep vao khoang an toan, tinh lai he so (giu trang thai bo loc). 1 = hop le */
uint8_t Controller_SetFilterTuning(ControlSystem_t *sys, const FilterTuning_t *tuning);
const FilterTuning_t *Controller_GetFilterTuning(void);
/* Bu nhiet mau IMU vua pop (sys->sensor.imu), goi TRUOC moi buoc xu ly.
 * imu_mode >= 1: mau co accel moi (chi bu accel khi do, tranh tru chong). */
void Controller_ApplyTempComp(ControlSystem_t *sys, uint8_t imu_mode);
/* Nhiet do chip da loc [degC] dung cho bu; NAN neu chua co */
float Controller_GetTempCompT(void);
/* 1 = da nhan tham so bo loc tu PC tu luc khoi dong */
uint8_t Controller_FilterTuningReceived(void);

/* KF online (thrust = KF * omega^2) dung trong Motor_Mixer. Gioi han an toan: */
#define KF_ONLINE_MIN           (0.25f * KF)
#define KF_ONLINE_MAX           (4.0f * KF)
/* 1 = hop le va da ap dung, 0 = ngoai [KF_ONLINE_MIN, KF_ONLINE_MAX] -> giu cu */
uint8_t Controller_SetKF(float kf);
float   Controller_GetKF(void);
/* 1 = da nhan KF tu PC tu luc khoi dong */
uint8_t Controller_KFReceived(void);

/* Torque feedforward roll/pitch [N*m] tu PC: bu torque lech co dinh (trong tam
 * lech, luc day motor khong deu) de luc cat canh khong phai cho I tich luy.
 * Gia tri la torque can o hover (thrust = m*g); mixer nhan
 * ff * clamp(thrust / (m*g), 0, TORQUE_FF_THRUST_RATIO_MAX) vi torque do trong
 * tam lech = thrust * do lech -> tang dan theo ga, = 0 khi motor tat.
 * Giu qua reset sensor, ve 0 khi tat nguon. */
#define TORQUE_FF_MAX_NM            0.3f
#define TORQUE_FF_THRUST_RATIO_MAX  1.5f
/* 1 = hop le va da ap dung, 0 = NaN / vuot +-TORQUE_FF_MAX_NM -> giu cu */
uint8_t Controller_SetTorqueFF(float tau_x, float tau_y);
/* torque_ff = ff * ti le thrust, torque_total = torque_pid + torque_ff.
 * thrust = luc day dua vao mixer [N]. Goi sau Controller_Rate_Loop. */
void Controller_ComputeTorqueTotal(ControlSystem_t *sys, float thrust);

void Controller_ApplyAccelCalibration(ControlSystem_t *sys, const float offset_m_s2[3],
                                      float trim_roll_rad, float trim_pitch_rad,
                                      uint8_t capture_trim);
/* --- Control Loops --- */
void Controller_Rate_Loop(RateController_t *rctrl, DroneState_t *state, Torque_t *torque_pid, RateSetpoint_t *rate_sp);
void Controller_Angle_Loop(AngleController_t *actrl, DroneState_t *state, AngleSetpoint_t *angle_sp,RateSetpoint_t *rate_sp);
void Controller_Mixer(ControlSystem_t *sys);

/* --- Altitude (goi o VELOCITY_LOOP_HZ, sau Convert_BodyToWorld) --- */
void AltEst_Reset(AltitudeEstimator_t *e);
void AltEst_Update(ControlSystem_t *sys);
/* allow = 1: duoc phep giu do cao (FLIGHT, da bay, PID bat). Khi dang giu,
 * ghi de signals.thrust_sp; khi thoat tra thrust_sp ve thrust_manual. */
/* allow   : duoc phep giu do cao (FLIGHT, da bay, PID chay)
 * airborne: dang bay o IDLE/FLIGHT voi PID chay -> thoat giu do cao thi chuyen muot */
void AltHold_Update(ControlSystem_t *sys, uint8_t allow, uint8_t airborne);

#endif