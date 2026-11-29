#ifndef DRIVERS_RF24_H_
#define DRIVERS_RF24_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "flight_system.h"


#define PID_RX_SCALE 100.0f

/* =========================================================
 * NRF24L01 COMMANDS
 * ========================================================= */

#define CMD_R_REGISTER      0x00
#define CMD_W_REGISTER      0x20
#define CMD_R_RX_PAYLOAD    0x61
#define CMD_W_TX_PAYLOAD    0xA0
#define CMD_FLUSH_TX        0xE1
#define CMD_FLUSH_RX        0xE2
#define CMD_REUSE_TX_PL     0xE3
#define CMD_R_RX_PL_WID     0x60
#define CMD_ACTIVATE        0x50
#define CMD_NOP             0xFF

/* =========================================================
 * REGISTER MAP
 * ========================================================= */

#define REG_CONFIG          0x00
#define REG_EN_AA           0x01
#define REG_EN_RXADDR       0x02
#define REG_SETUP_AW        0x03
#define REG_SETUP_RETR      0x04
#define REG_RF_CH           0x05
#define REG_RF_SETUP        0x06
#define REG_STATUS          0x07
#define REG_OBSERVE_TX      0x08
#define REG_RX_ADDR_P0      0x0A
#define REG_TX_ADDR         0x10
#define REG_RX_PW_P0        0x11
#define REG_FIFO_STATUS     0x17
#define REG_DYNPD           0x1C
#define REG_FEATURE         0x1D

/* =========================================================
 * FIFO STATUS BITS
 * ========================================================= */

#define FIFO_TX_REUSE       (1 << 6)
#define FIFO_TX_FULL        (1 << 5)
#define FIFO_TX_EMPTY       (1 << 4)
#define FIFO_RX_FULL        (1 << 1)
#define FIFO_RX_EMPTY       (1 << 0)

#define FIFO_STATUS_TX_EMPTY 0x10

/* =========================================================
 * STATUS FLAGS
 * ========================================================= */

#define STATUS_RX_DR        0x40
#define STATUS_TX_DS        0x20
#define STATUS_MAX_RT       0x10
#define STATUS_TX_FULL      0x01

#define STATUS_CLEAR_ALL    0x70

/* =========================================================
 * RF24 TELEMETRY CONFIG
 * ========================================================= */

#define RF24_CHUNK_SIZE     32
#define RF24_CHUNK_COUNT    3
#define RF24_FRAME_SIZE     96

/* =========================================================
 * GPIO PINS 
 * ========================================================= */

#define RF24_CE_LOW()   HAL_GPIO_WritePin(RF24_CE_GPIO_Port, RF24_CE_Pin, GPIO_PIN_RESET)
#define RF24_CE_HIGH()  HAL_GPIO_WritePin(RF24_CE_GPIO_Port, RF24_CE_Pin, GPIO_PIN_SET)

#define RF24_CSN_LOW()  HAL_GPIO_WritePin(RF24_CSN_GPIO_Port, RF24_CSN_Pin, GPIO_PIN_RESET)
#define RF24_CSN_HIGH() HAL_GPIO_WritePin(RF24_CSN_GPIO_Port, RF24_CSN_Pin, GPIO_PIN_SET)
/* =========================================================
 * PACKET ID
 * ========================================================= */

typedef enum
{
    PKT_FRAME96 = 0x01

} PacketID_t;

typedef enum
{
    RX_PID_RATE_ANGLE_ID = 0x1001,
    RX_PID_POS_VEL_ID    = 0x1002,
    RX_RESET_SENSORS_ID  = 0x3001

} RxPidPacketID_t;

typedef enum
{
    ACK_STATUS_OK       = 0x01,
    ACK_STATUS_BAD_ID   = 0xE1,
    ACK_STATUS_BAD_SIZE = 0xE2

} AckStatus_t;

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;
    uint8_t  chunk_idx;
    uint8_t  status;

} AckPayload_t;

typedef struct __attribute__((packed))
{
    uint16_t id;
    uint32_t sequence;

    int16_t rate[3][3];
    int16_t angle[3][3];

} RxPidRateAngle_t;

typedef struct __attribute__((packed))
{
    uint16_t id;
    uint32_t sequence;

    int16_t position[3][3];
    int16_t velocity[3][3];

} RxPidPosVel_t;

#define RX_RESET_SENSORS_MAGIC 0x5253U
/* Packet1.status_flags */
#define TELEM_STATUS_ACCEL_OFFSET_VALID  0x0001U   /* da nhan offset accel tu PC */
#define TELEM_STATUS_ON_GROUND           0x0002U   /* con tren dat, I dang bi khoa */
#define TELEM_STATUS_FLIGHT_TUNING_SET   0x0004U   /* da nhan FlightTuning tu PC */
/* 0x0008 cu (angle_sp trong motor_rpm) da bo, nay dung lai: */
#define TELEM_STATUS_ACCEL_IN_FLIGHT     0x0008U   /* 1 = dung accel khi bay, 0 = chi gyro */
#define TELEM_STATUS_FILTER_TUNING_SET   0x0010U   /* da nhan FilterTuning tu PC */
#define TELEM_STATUS_KF_SET              0x0020U   /* da nhan KF tu PC */
#define TELEM_STATUS_CALIBRATING         0x0040U   /* dang lay mau goc / bias gyro sau reset */
#define TELEM_STATUS_VBAT_LOW            0x0080U   /* pin < VBAT_ARM_MIN: cam ARM */
/* bit 8..11 : so lan reset sensor tu luc boot (mod 16)
 * bit 12..13: nguon reset sensor gan nhat (ResetSource_t: 0 boot, 1 USER button, 2 PC)
 * bit 14..15: ly do boot MCU (BootReason_t: 0 nguon, 1 nut RESET/NRST, 2 SW, 3 watchdog) */
#define TELEM_STATUS_RESET_COUNT_SHIFT   8U
#define TELEM_STATUS_RESET_SOURCE_SHIFT  12U
#define TELEM_STATUS_BOOT_REASON_SHIFT   14U
/* Lenh RESET ALL (RX_RESET_SENSORS_MAGIC): ack code 5 */
#define RESET_SENSORS_ACK_CODE           5U

/* Packet4.cf_weight_*: trong so tin accel CF [0..1] * TELEM_CF_WEIGHT_SCALE (uint8) */
#define TELEM_CF_WEIGHT_SCALE            255.0f
/* Packet4.cf_bias_*: bias gyro hoc online [rad/s] * TELEM_CF_BIAS_SCALE (int16,
 * 1e-5 rad/s / LSB, +-0.327 rad/s > CF_BIAS_MAX_RAD_S) */
#define TELEM_CF_BIAS_SCALE              100000.0f
/* Packet4.mag_*: [uT] * TELEM_MAG_SCALE (int16, 0.01 uT / LSB, +-327 uT) */
#define TELEM_MAG_SCALE                  100.0f
/* Packet4.alt_*: m, m/s, m/s^2 * TELEM_SCALE (int16, 1 mm / LSB) */
/* Packet4.alt_flags */
#define TELEM_ALT_ENGAGED                0x01U   /* dang giu do cao */
#define TELEM_ALT_VALID                  0x02U   /* estimator dung duoc */
#define TELEM_ALT_SOURCE_SHIFT           2U      /* bit 2..3 = AltSource_t */
#define TELEM_ALT_SOURCE_MASK            0x0CU
#define TELEM_ALT_TOF_REJECTED           0x10U   /* mau TOF cuoi bi loai (ngoai cong) */
#define TELEM_ALT_BLENDING               0x20U   /* dang chuyen muot ga tay -> giu do cao */
/* Packet4.throttle_stick: can ga [0..1] * 255 */
#define TELEM_THROTTLE_SCALE             255.0f
/* Packet5 chan doan rung */
#define TELEM_VIB_GYRO_SCALE             100.0f   /* deg/s * 100 */
#define TELEM_VIB_ACCEL_SCALE            1000.0f  /* m/s^2 * 1000 */
#define TELEM_TEMP_SCALE                 100.0f   /* degC * 100 (Packet2.imu_temp) */
/* Packet4.ctrl_flags */
#define TELEM_CTRL_PID_RATE_ANGLE_SET    0x01U   /* da nhan PID Rate+Angle tu PC */
/* Packet5.kf: KF dang dung [N/(rad/s)^2] * TELEM_KF_SCALE (uint16, 1e-8 / LSB) */
#define TELEM_KF_SCALE                   1.0e8f

/* He so int16 cua telemetry: gia tri = int16 / TELEM_SCALE (0.001 / LSB, +-32.767) */
#define TELEM_SCALE                      1000.0f

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: tham so bo loc
 *  values[1] = gyro LPF cutoff [Hz] * 10   values[2] = accel LPF cutoff [Hz] * 10
 *  values[3] = (1 - CF alpha tren dat) * 1e6 (uint16)
 *  values[4] = (1 - CF alpha khi bay) * 1e6 (uint16)
 *  values[5] = FILTER_FLAG_* (bit0 accel khi bay)
 *  values[6] = FILTER_EXT_MARKER ('AE') -> co phan uoc luong goc:
 *    [7] norm sigma [m/s^2]*1000   [8] rate sigma [deg/s]*10
 *    [9] angle sigma [deg]*100     [10] nguong bay (x m g)*1000
 *    [11] settle alpha*10000       [12] settle nguong xong [deg]*100
 *    [13] settle xong [ms]         [14] settle toi da [ms] (0 = tat)
 *    [15] FILTER_EXT_FLAG_*        [16] bias Ki gain*1000
 *    [17] deadband vong angle [deg]*100
 *  ack code 8 */
#define RX_FILTER_TUNING_MAGIC   0x4C46U   /* 'LF' */
#define FILTER_CUTOFF_RX_SCALE   10.0f
#define FILTER_ALPHA_RX_SCALE    1000000.0f
#define FILTER_TUNING_ACK_CODE   8U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: dat KF online
 *  values[1..2] = KF dang float32 (4 byte little-endian, values[1] = 2 byte thap)
 *  KF ngoai [KF_ONLINE_MIN, KF_ONLINE_MAX] -> bo qua, KHONG ack. ack code 9 */
#define RX_KF_MAGIC              0x4B46U   /* 'KF' */
#define KF_ACK_CODE              9U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: torque feedforward roll/pitch
 *  values[1] = tau_x [N*m] * TORQUE_FF_RX_SCALE, values[2] = tau_y (int16, 1e-4 N*m / LSB)
 *  Vuot +-TORQUE_FF_MAX_NM -> bo qua, KHONG ack. ack code 13 */
#define RX_TORQUE_FF_MAGIC       0x5446U   /* 'TF' */
#define TORQUE_FF_RX_SCALE       10000.0f
#define TORQUE_FF_ACK_CODE       13U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: doi map motor realtime
 *  values[1..4] = kenh TIM2 (1..4) cho FL, FR, BL, BR (phai la hoan vi)
 *  Chi nhan khi mode SAFETY / TEST. ack code 10, sai -> ack MOTOR_CMD_REJECT */
#define RX_MOTOR_MAP_MAGIC       0x4D4DU   /* 'MM' */
#define MOTOR_MAP_ACK_CODE       10U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: quay 1 motor
 *  values[1] = MotorTestTarget_t (0 = motor logic FL/FR/BL/BR, 1 = kenh TIM2)
 *  values[2] = index 0..3 (FL,FR,BL,BR hoac CH1..CH4)
 *  values[3] = duty * 1000 (0 = DUNG; kep MOTOR_TEST_DUTY_MAX)
 *  values[4] = thoi gian [ms] (kep MOTOR_TEST_DURATION_MAX) -> PC gui lai de giu quay
 *  Chi nhan khi mode TEST (lenh DUNG thi luon nhan). ack code 11 */
#define RX_MOTOR_TEST_MAGIC      0x544DU   /* 'MT' */
#define MOTOR_TEST_ACK_CODE      11U
/* Lenh motor bi tu choi (sai mode / tham so sai). ack_seq16 = seq lenh do */
#define MOTOR_CMD_REJECT_ACK_CODE 12U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: cau hinh GPS
 *  values[1] = chu ky do [ms] (40..1000)    values[2] = GPS_GNSS_* mask (gps.h)
 *  values[3] = dynmodel                     values[4] = min elevation [deg]
 *  values[5] = min C/N0 [dBHz]
 *  values[6] = min SV (gps_ok)              values[7] = hAcc bat [cm]
 *  values[8] = hAcc tat [cm]                values[9] = sAcc max [cm/s]
 *  values[10] = GPS_CFG_FLAG_*
 *  Nguong nav ap dung ngay. Phan receiver (co GPS_CFG_FLAG_RECEIVER) chi nhan khi
 *  SAFETY (doi he ve tinh -> GPS mat fix vai giay); ket qua ACK/NAK cua GPS
 *  xem o Packet6.gps_cfg_status. Gia tri sai -> khong ack.
 *  ack code 14, dang ARM ma co co RECEIVER -> ack GPS_CFG_REJECT (khong doi gi) */
#define RX_GPS_CONFIG_MAGIC      0x4743U   /* 'GC' */
#define GPS_CFG_FLAG_RECEIVER    0x0001U   /* gui cau hinh xuong module GPS */
#define GPS_CONFIG_ACK_CODE      14U
#define GPS_CONFIG_REJECT_ACK_CODE 15U

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: tham so cat canh / nghieng
 *  values[1] = pid_enable_ratio * 1000    values[2] = landed_ratio * 1000
 *  values[3] = ground_return_ratio * 1000 values[4] = airborne_confirm_ms
 *  values[5] = tilt_comp_max * 1000       values[6] = max_tilt [deg] * 100
 *  ack code 7 */
#define RX_FLIGHT_TUNING_MAGIC  0x4654U   /* 'FT' */
/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: dat offset accel + trim,
 * values[1..3] = X/Y/Z [m/s^2] * ACCEL_OFFSET_RX_SCALE, ack code 6 */
#define RX_ACCEL_OFFSET_MAGIC  0x414FU   /* 'AO' */
/* values[4..5] = trim roll/pitch [deg] * ACCEL_TRIM_RX_SCALE, values[6] = RX_ACCEL_FLAG_* */
#define RX_ACCEL_FLAG_CAPTURE_TRIM  0x0001U   /* lay goc hien tai (trung binh ~1 s) lam trim */

typedef struct __attribute__((packed))
{
    uint16_t id;
    uint32_t sequence;
    int16_t values[18];
} RxResetSensors_t;

_Static_assert(sizeof(RxResetSensors_t) == sizeof(RxPidRateAngle_t),
               "Reset payload must use the full PID payload size");

typedef struct
{
    uint8_t active;
    uint16_t id;
    uint16_t expected_len;
    uint16_t received_len;
    uint8_t buffer[sizeof(RxPidRateAngle_t)];
} PidRxAssembler_t;
/* =========================================================
 * TELEMETRY LAYOUT
 *
 * Moi burst = 3 goi 32 byte (FIFO TX nRF24 chua dung 3 payload), cung sequence:
 *   slot 0: Packet1 TRANG THAI BAY  (moi burst)
 *   slot 1: Packet2 DIEU KHIEN      (moi burst)
 *   slot 2: xoay vong theo sequence & 7:
 *           0, 4       -> Packet3 GPS       (~100 Hz)
 *           1, 5       -> Packet6 NAV       (~100 Hz)
 *           3          -> Packet7 GPS-DEBUG (~50 Hz)
 *           7          -> Packet8 GPS-COV   (~50 Hz)
 *           2          -> Packet4 DEBUG     (~50 Hz)
 *           6          -> Packet5 CAU HINH  (~50 Hz)
 *   (GPS chi cap nhat 10 Hz -> 50 Hz moi goi GPS da du.)
 * PC ghep P1 + P2 cung sequence; P3..P8 lay ban moi nhat.
 * ========================================================= */

#define TELEM_ID_STATE    1U
#define TELEM_ID_CONTROL  2U
#define TELEM_ID_GPS      3U
#define TELEM_ID_DEBUG    4U
#define TELEM_ID_CONFIG   5U
#define TELEM_ID_NAV      6U
#define TELEM_ID_GPS_DEBUG 7U
#define TELEM_ID_GPS_COV  8U

/* Packet1.thrust: N * TELEM_THRUST_SCALE (int16, 0.01 N / LSB, +-327 N) */
#define TELEM_THRUST_SCALE               100.0f

/* Packet3.fix: bit 0..2 fix_type, bit 3 gnssFixOK, bit 4 lat/lon/hMSL hop le */
#define TELEM_GPS_FIX_TYPE_MASK          0x07U
#define TELEM_GPS_FIX_OK                 0x08U
#define TELEM_GPS_LLH_VALID              0x10U

/* =========================================================
 * PACKET 1 - TRANG THAI BAY (32 BYTE, moi burst)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_STATE */
    uint16_t sequence;

    uint16_t status_flags;  /* TELEM_STATUS_* */
    uint8_t  ack_code;      /* ma lenh PC cuoi drone da ap dung (0 = chua co) */
    uint16_t ack_seq16;     /* sequence (16 bit thap) cua lenh do */
    uint8_t  mode;          /* SystemMode_t */
    uint16_t battery_mv;    /* mV */

    int16_t  euler_x;       /* rad * TELEM_SCALE */
    int16_t  euler_y;
    int16_t  euler_z;

    int16_t  omega_x;       /* rad/s * TELEM_SCALE (+-32.7 rad/s) */
    int16_t  omega_y;
    int16_t  omega_z;

    int16_t  accel_body_x;  /* m/s^2 * TELEM_SCALE */
    int16_t  accel_body_y;
    int16_t  accel_body_z;

    uint16_t drone_tick_ms; /* HAL_GetTick() & 0xFFFF luc dung frame (quay vong 65.5 s) */
    uint8_t  imu_gap_count; /* so lan dt gyro > 1.5 chu ky (mat / tre mau IMU), mod 256 */

} Packet1_t;

/* =========================================================
 * PACKET 2 - DIEU KHIEN (32 BYTE, moi burst)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_CONTROL */
    uint16_t sequence;

    int16_t  thrust_sp;     /* N * TELEM_THRUST_SCALE */
    int16_t  angle_sp_roll; /* rad * TELEM_SCALE */
    int16_t  angle_sp_pitch;

    int16_t  rate_sp_p;     /* rad/s * TELEM_SCALE */
    int16_t  rate_sp_q;
    int16_t  rate_sp_r;

    int16_t  tau_x;         /* N*m * TELEM_SCALE */
    int16_t  tau_y;
    int16_t  tau_z;

    int16_t  distance;      /* mm */
    uint16_t tof_sample_sequence; /* sample count, reset epoch, latest-sample validity */
    float    baro_alt;

    int16_t  imu_temp;      /* nhiet do chip BMX160 [degC] * TELEM_TEMP_SCALE (~1 Hz) */
    uint8_t  reserved;

} Packet2_t;

/* =========================================================
 * PACKET 3 - GPS (32 BYTE, slot xoay vong)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_GPS */
    uint16_t sequence;

    int32_t  lat_e7;        /* 1e-7 deg */
    int32_t  lon_e7;
    int32_t  hmsl_mm;

    int16_t  vel_n_mm_s;    /* mm/s (+-32.7 m/s), lam tron gan nhat */
    int16_t  vel_e_mm_s;
    int16_t  vel_d_mm_s;

    uint16_t h_acc_cm;      /* kep 65535 */
    uint16_t v_acc_cm;
    uint16_t s_acc_mm_s;    /* kep 65535 */
    uint16_t pdop_x100;
    uint8_t  num_sv;
    uint8_t  fix;           /* TELEM_GPS_* */
    uint8_t  update_count;  /* so khung NAV-PVT (mod 256): doi = co du lieu moi */

} Packet3_t;

/* =========================================================
 * PACKET 4 - DEBUG (32 BYTE, slot xoay vong)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_DEBUG */
    uint16_t sequence;

    int16_t  mag_x;         /* uT * TELEM_MAG_SCALE */
    int16_t  mag_y;
    int16_t  mag_z;

    int16_t  cf_bias_phi;   /* rad/s * TELEM_CF_BIAS_SCALE */
    int16_t  cf_bias_theta;

    uint8_t  cf_weight_phi; /* trong so accel CF * TELEM_CF_WEIGHT_SCALE */
    uint8_t  cf_weight_theta;

    /* ---- Altitude estimator / hold ---- */
    int16_t  alt_h;         /* do cao uoc luong [m] * TELEM_SCALE */
    int16_t  alt_v;         /* van toc dung (len +) [m/s] * TELEM_SCALE */
    int16_t  alt_z_sp;      /* setpoint do cao [m] * TELEM_SCALE */
    int16_t  alt_vz_sp;     /* setpoint van toc [m/s] * TELEM_SCALE */
    int16_t  alt_tof_h;     /* mau TOF cuoi da bu nghieng [m] * TELEM_SCALE */
    int16_t  alt_accel_bias;/* bias accel z hoc duoc [m/s^2] * TELEM_SCALE */
    uint8_t  alt_flags;     /* TELEM_ALT_* */
    uint8_t  throttle_stick;/* can ga * TELEM_THROTTLE_SCALE */
    uint8_t  ctrl_flags;    /* TELEM_CTRL_* */
    uint8_t  alt_reanchor;  /* so lan estimator do cao bi neo lai (troi), mod 256 */
    uint8_t  alt_stick_center; /* can ga "giua" chot luc vao giu do cao * 255 */

} Packet4_t;

/* =========================================================
 * PACKET 5 - CAU HINH (32 BYTE, slot xoay vong)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_CONFIG */
    uint16_t sequence;

    int16_t  euler_offset_x; /* deg * TELEM_SCALE (= -trim) */
    int16_t  euler_offset_y;
    uint16_t kf;             /* KF * TELEM_KF_SCALE */

    uint8_t  motor_map[4];   /* kenh TIM2 (1..4) cua FL, FR, BL, BR */
    uint8_t  motor_test;     /* MOTOR_TEST_STATUS_* (PWM.h) */
    uint16_t motor_test_duty; /* duty * 1000 dang test */

    /* ---- Chan doan (max / RMS tu goi Packet5 truoc) ---- */
    uint16_t imu_overflow;   /* tong mau gyro bo vi hang doi day (main bi chan > 20 ms) */
    uint16_t imu_dropped;    /* tong mau gyro mat vi lenh doc bi hoan chong */
    uint8_t  imu_max_depth;  /* hang doi gyro sau nhat (1 = 1.25 ms tre) */
    uint8_t  loop_max_task;  /* chi so tac vu chay lau nhat (scheduler_tasks[]) */
    uint16_t loop_max_us;    /* thoi gian tac vu do [us] */
    uint16_t tof_read_max_us;/* doc TOF lau nhat [us] */
    uint16_t rf_max_rt;      /* tong so lan nRF24 gui that bai (MAX_RT) */
    uint16_t gyro_vib;       /* RMS rung gyro [deg/s] * TELEM_VIB_GYRO_SCALE */
    uint16_t accel_vib;      /* RMS rung accel [m/s^2] * TELEM_VIB_ACCEL_SCALE */

} Packet5_t;

/* =========================================================
 * PACKET 6 - NAV (32 BYTE, slot xoay vong)
 *   Buoc A: tinh trang GPS + vi tri N/E/D so voi home (GPS tho).
 *   Cac buoc sau them van toc / vi tri uoc luong + setpoint vao reserved.
 * ========================================================= */

/* Packet6.flags */
#define TELEM_NAV_GPS_OK      0x01U
#define TELEM_NAV_HOME_SET    0x02U
/* Packet6.gps_cfg_status: bit 0..3 GPS_CfgStatus_t (gps.h) */
#define TELEM_GPS_CFG_STATUS_MASK   0x0FU
#define TELEM_GPS_CFG_NAV_FROM_PC   0x10U   /* nguong nav da nhan tu PC */
#define TELEM_GPS_CFG_RX_FROM_PC    0x20U   /* cau hinh receiver da nhan tu PC */

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_NAV */
    uint16_t sequence;

    uint8_t  flags;         /* TELEM_NAV_* */
    uint8_t  fail_reasons;  /* GPS_NAV_FAIL_* (1_Estimation/gps_navigation.h) */

    int32_t  pos_n_cm;      /* vi tri so voi home (GPS tho) */
    int32_t  pos_e_cm;
    int32_t  pos_d_cm;

    /* ---- Cau hinh GPS dang dung (lenh 'GC') ---- */
    uint16_t gps_meas_period_ms;
    uint8_t  gps_gnss_mask;     /* GPS_GNSS_* */
    uint8_t  gps_dynmodel;
    int8_t   gps_min_elev_deg;
    uint8_t  gps_min_cno_dbhz;
    uint8_t  nav_min_sv;
    uint16_t nav_hacc_on_cm;
    uint16_t nav_hacc_off_cm;
    uint8_t  nav_sacc_max_cm_s;
    uint8_t  gps_cfg_status;    /* TELEM_GPS_CFG_* */
    uint8_t  gps_cfg_count;     /* so lan cau hinh receiver thanh cong (mod 256) */

    uint8_t  reserved;

} Packet6_t;

/* =========================================================
 * PACKET 7 - GPS-DEBUG (32 BYTE, slot xoay vong)
 *   NAV-COV (sigma tung truc) + thoi gian + suc khoe driver GPS.
 * ========================================================= */

/* Packet7.cov_flags */
#define TELEM_GPSD_POS_COV_VALID   0x01U
#define TELEM_GPSD_VEL_COV_VALID   0x02U
#define TELEM_GPSD_COV_SAME_EPOCH  0x04U   /* NAV-COV cung epoch NAV-PVT moi nhat */
#define TELEM_GPSD_COV_CFG_SHIFT   3U      /* bit 3..4: GPS_AckResult_t bat NAV-COV */
#define TELEM_GPSD_COV_CFG_MASK    0x18U
/* Packet7.init_info */
#define TELEM_GPSD_INIT_RESULT_MASK 0x07U  /* GPS_InitResult_t */
/* bit 3..4: baud GPS tra loi luc init: 0 DEFAULT 38400 (moi cap nguon),
 * 1 TARGET (da cau hinh san), 2 LEGACY 115200 (firmware cu), 3 khac */
#define TELEM_GPSD_INIT_BAUD_SHIFT  3U
#define TELEM_GPSD_INIT_BAUD_MASK   0x18U
/* sigma khong hop le / chua co */
#define TELEM_GPSD_SIGMA_INVALID   0xFFFFU

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_GPS_DEBUG */
    uint16_t sequence;

    uint32_t itow_ms;       /* NAV-PVT moi nhat: GPS time of week [ms] */
    uint16_t pvt_age_ms;    /* HAL_GetTick() - luc giai ma NAV-PVT do (kep 65535) */

    uint16_t pos_sig_n_mm;  /* sqrt(NAV-COV posCovNN) [mm], kep 65534, 65535 = khong co */
    uint16_t pos_sig_e_mm;
    uint16_t pos_sig_d_mm;
    int8_t   pos_corr_ne;   /* posCovNE / (sig_n sig_e) * 100 */
    uint16_t vel_sig_n_mm_s;/* sqrt(velCovNN) [mm/s] */
    uint16_t vel_sig_e_mm_s;
    uint16_t vel_sig_d_mm_s;
    uint8_t  cov_flags;     /* TELEM_GPSD_* */

    uint16_t ubx_ck_errors; /* tong khung UBX sai checksum (mod 65536) */
    uint16_t uart_errors;   /* tong loi UART overrun / framing / noise */
    uint16_t rx_overflow;   /* tong byte DMA ghi de truoc khi kip doc */
    uint8_t  rx_age_ms;     /* HAL_GetTick() - lan cuoi nhan byte (kep 255 = GPS im lang) */
    uint8_t  init_info;     /* TELEM_GPSD_INIT_* */
    uint8_t  nak_count;     /* tong ACK-NAK tu GPS (mod 256) */

} Packet7_t;

/* =========================================================
 * PACKET 8 - GPS-COV (32 BYTE, slot xoay vong)
 *   NAV-COV day du: moi ma tran 3x3 doi xung (vi tri, van toc) gui 3 sigma +
 *   3 he so tuong quan -> PC dung lai du 6 phan tu:
 *     cov_ii = sig_i^2 ;  cov_ij = rho_ij * sig_i * sig_j
 *   (12 float = 48 byte khong vua 32 byte; sigma + rho giu ma tran luon xac dinh duong.)
 *   cov_flags dung chung bit TELEM_GPSD_POS_COV_VALID / VEL_COV_VALID / COV_SAME_EPOCH.
 * ========================================================= */

/* Packet8.*_rho_*: he so tuong quan [-1..1] * TELEM_GPSCOV_RHO_SCALE (int16) */
#define TELEM_GPSCOV_RHO_SCALE     10000.0f

typedef struct __attribute__((packed))
{
    uint8_t  id;            /* TELEM_ID_GPS_COV */
    uint16_t sequence;

    uint32_t cov_itow_ms;   /* iTOW cua khung NAV-COV nay (so voi Packet7.itow_ms) */

    uint16_t pos_sig_n_mm;  /* sqrt(posCovNN) [mm], kep 65534, 65535 = khong co */
    uint16_t pos_sig_e_mm;
    uint16_t pos_sig_d_mm;
    int16_t  pos_rho_ne;    /* posCovNE / (sig_n sig_e) * TELEM_GPSCOV_RHO_SCALE */
    int16_t  pos_rho_nd;
    int16_t  pos_rho_ed;

    uint16_t vel_sig_n_mm_s;/* sqrt(velCovNN) [mm/s], kep 65534, 65535 = khong co */
    uint16_t vel_sig_e_mm_s;
    uint16_t vel_sig_d_mm_s;
    int16_t  vel_rho_ne;
    int16_t  vel_rho_nd;
    int16_t  vel_rho_ed;

    uint8_t  cov_flags;     /* TELEM_GPSD_POS_COV_VALID | VEL_COV_VALID | COV_SAME_EPOCH */

} Packet8_t;

typedef union
{
    Packet3_t gps;
    Packet4_t debug;
    Packet5_t config;
    Packet6_t nav;
    Packet7_t gps_debug;
    Packet8_t gps_cov;

} TelemetrySlot_t;

typedef struct __attribute__((packed))
{
    Packet1_t       p1;
    Packet2_t       p2;
    TelemetrySlot_t slot;

} TelemetryFrame96_t;

/* =========================================================
 * SIZE CHECK
 * ========================================================= */

_Static_assert(sizeof(Packet1_t) == 32, "Packet1 size error");
_Static_assert(sizeof(Packet2_t) == 32, "Packet2 size error");
_Static_assert(sizeof(Packet3_t) == 32, "Packet3 size error");
_Static_assert(sizeof(Packet4_t) == 32, "Packet4 size error");
_Static_assert(sizeof(Packet5_t) == 32, "Packet5 size error");
_Static_assert(sizeof(Packet6_t) == 32, "Packet6 size error");
_Static_assert(sizeof(Packet7_t) == 32, "Packet7 size error");
_Static_assert(sizeof(Packet8_t) == 32, "Packet8 size error");
_Static_assert(sizeof(TelemetrySlot_t) == 32, "Slot size error");
_Static_assert(sizeof(TelemetryFrame96_t) == 96, "Frame size error");
_Static_assert(sizeof(RxPidRateAngle_t) == 42, "RxPidRateAngle size error");
_Static_assert(sizeof(RxPidPosVel_t) == 42, "RxPidPosVel size error");
_Static_assert(sizeof(RxResetSensors_t) == 42, "RxResetSensors size error");

/* =========================================================
 * RF24 API
 * ========================================================= */

void NRF24_IRQHandler(void);
void NRF24_Init(void);
void NRF24_ResetLink(void);
void NRF24_Send(void);
void NRF24_BindControlSystem(ControlSystem_t *sys);
bool NRF24_ApplyRxCommand(ControlSystem_t *sys, const uint8_t *payload, uint16_t length);
/* 1 = da nhan PID Rate+Angle tu PC tu khi MCU khoi dong (chua co thi cam ARM) */
uint8_t NRF24_IsRateAnglePidReceived(void);

#endif