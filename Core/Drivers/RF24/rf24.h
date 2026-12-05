#ifndef DRIVERS_RF24_H_
#define DRIVERS_RF24_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "flight_system.h"
#include "5_Supervisor/fault_report.h"

#define PID_RX_SCALE 100.0f

/* ============================================================
 *                     NRF24L01 COMMANDS
 * ============================================================ */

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

/* ============================================================
 *                        REGISTER MAP
 * ============================================================ */

#define REG_CONFIG          0x00
#define REG_EN_AA           0x01
#define REG_EN_RXADDR       0x02
#define REG_SETUP_AW        0x03
#define RF24_CHAIN_SEND          1
#define RF24_SEND_MIN_PERIOD_US  1250U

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

/* ============================================================
 *                      FIFO STATUS BITS
 * ============================================================ */

#define FIFO_TX_REUSE       (1 << 6)
#define FIFO_TX_FULL        (1 << 5)
#define FIFO_TX_EMPTY       (1 << 4)
#define FIFO_RX_FULL        (1 << 1)
#define FIFO_RX_EMPTY       (1 << 0)

#define FIFO_STATUS_TX_EMPTY 0x10

/* ============================================================
 *                        STATUS FLAGS
 * ============================================================ */

#define STATUS_RX_DR        0x40
#define STATUS_TX_DS        0x20
#define STATUS_MAX_RT       0x10
#define STATUS_TX_FULL      0x01

#define STATUS_CLEAR_ALL    0x70

/* ============================================================
 *                   RF24 TELEMETRY CONFIG
 * ============================================================ */

#define RF24_CHUNK_SIZE     32
#define RF24_CHUNK_COUNT    3
#define RF24_FRAME_SIZE     96

/* ============================================================
 *                         GPIO PINS
 * ============================================================ */

#define RF24_CE_LOW()   HAL_GPIO_WritePin(RF24_CE_GPIO_Port, RF24_CE_Pin, GPIO_PIN_RESET)
#define RF24_CE_HIGH()  HAL_GPIO_WritePin(RF24_CE_GPIO_Port, RF24_CE_Pin, GPIO_PIN_SET)

#define RF24_CSN_LOW()  HAL_GPIO_WritePin(RF24_CSN_GPIO_Port, RF24_CSN_Pin, GPIO_PIN_RESET)
#define RF24_CSN_HIGH() HAL_GPIO_WritePin(RF24_CSN_GPIO_Port, RF24_CSN_Pin, GPIO_PIN_SET)
/* ============================================================
 *                         PACKET ID
 * ============================================================ */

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
#define TELEM_STATUS_ACCEL_OFFSET_VALID  0x0001U
#define TELEM_STATUS_ON_GROUND           0x0002U
#define TELEM_STATUS_FLIGHT_TUNING_SET   0x0004U
#define TELEM_STATUS_ACCEL_IN_FLIGHT     0x0008U
#define TELEM_STATUS_FILTER_TUNING_SET   0x0010U
#define TELEM_STATUS_KF_SET              0x0020U
#define TELEM_STATUS_CALIBRATING         0x0040U
#define TELEM_STATUS_VBAT_LOW            0x0080U
#define TELEM_STATUS_RESET_COUNT_SHIFT   8U
#define TELEM_STATUS_RESET_SOURCE_SHIFT  12U
#define TELEM_STATUS_BOOT_REASON_SHIFT   14U
#define RESET_SENSORS_ACK_CODE           5U

#define TELEM_CF_WEIGHT_SCALE            255.0f
#define TELEM_CF_BIAS_SCALE              100000.0f
#define TELEM_MAG_SCALE                  100.0f
#define TELEM_ALT_ENGAGED                0x01U
#define TELEM_ALT_VALID                  0x02U
#define TELEM_ALT_SOURCE_SHIFT           2U
#define TELEM_ALT_SOURCE_MASK            0x0CU
#define TELEM_ALT_TOF_REJECTED           0x10U
#define TELEM_ALT_BLENDING               0x20U
#define TELEM_ALT_INS_WANTED             0x40U
#define TELEM_ALT_SOURCE_INS             3U
#define TELEM_THROTTLE_SCALE             255.0f
#define TELEM_VIB_GYRO_SCALE             100.0f
#define TELEM_VIB_ACCEL_SCALE            1000.0f
#define TELEM_TEMP_SCALE                 100.0f
#define TELEM_CTRL_PID_RATE_ANGLE_SET    0x01U
#define TELEM_CTRL_RC_FAILSAFE           0x02U
#define TELEM_CTRL_RC_FS_NOFRAME         0x04U
#define TELEM_CTRL_RC_FS_DESCEND         0x08U
#define TELEM_CTRL_HLT_WARN_ALT          0x10U
#define TELEM_CTRL_HLT_WARN_BATT         0x20U
#define TELEM_CTRL_HLT_WARN_SENSOR       0x40U
#define TELEM_CTRL_HLT_WARN_EST          0x80U
#define TELEM_KF_SCALE                   1.0e8f

#define TELEM_SCALE                      1000.0f

#define RX_FILTER_TUNING_MAGIC   0x4C46U
#define FILTER_CUTOFF_RX_SCALE   10.0f
#define FILTER_ALPHA_RX_SCALE    1000000.0f
#define FILTER_TUNING_ACK_CODE   8U

#define RX_KF_MAGIC              0x4B46U
#define KF_ACK_CODE              9U

#define RX_TORQUE_FF_MAGIC       0x5446U
#define TORQUE_FF_RX_SCALE       10000.0f
#define TORQUE_FF_ACK_CODE       13U

#define RX_MOTOR_MAP_MAGIC       0x4D4DU
#define MOTOR_MAP_ACK_CODE       10U

#define RX_MOTOR_TEST_MAGIC      0x544DU
#define MOTOR_TEST_ACK_CODE      11U
#define MOTOR_CMD_REJECT_ACK_CODE 12U

#define RX_DEBUG_MOTOR_MAGIC     0x4444U
#define DEBUG_MOTOR_ACK_CODE     3U
#define DEBUG_MOTOR_RX_SCALE     1000.0f

#define RX_FILTER_BYPASS_MAGIC   0x4642U
#define FILTER_BYPASS_ACK_CODE   18U
#define FILTER_BYPASS_REJECT_ACK_CODE 19U

#define RX_MAG_CAL_MAGIC         0x4D43U
#define RX_MAG_CAL_FLAG_DEFAULT  0x0001U
#define MAG_CAL_ACK_CODE         20U
#define MAG_CAL_REJECT_ACK_CODE  21U

#define RX_TELEM_CFG_MAGIC       0x4254U
#define TELEM_CFG_ACK_CODE       16U
#define TELEM_CFG_REJECT_ACK_CODE 17U

#define RX_FAULT_CLEAR_MAGIC     0x4643U
#define FAULT_CLEAR_ACK_CODE     22U

#define RX_ARM_PERMIT_MAGIC      0x4152U
#define ARM_PERMIT_ACK_CODE      23U
#define ARM_PERMIT_REJECT_ACK_CODE 24U

#define RX_INS_CFG_MAGIC         0x4547U
#define INS_CFG_ACK_CODE         25U
#define INS_CFG_REJECT_ACK_CODE  26U

#define RX_TELEM_VARS_MAGIC      0x5654U
#define TELEM_VARS_ACK_CODE      29U
#define TELEM_VARS_REJECT_ACK_CODE 30U

#define RX_POS_HOLD_MAGIC        0x5048U
#define POS_HOLD_ACK_CODE        27U
#define POS_HOLD_REJECT_ACK_CODE 28U

#define RX_GPS_CONFIG_MAGIC      0x4743U
#define GPS_CFG_FLAG_RECEIVER    0x0001U
#define GPS_CONFIG_ACK_CODE      14U
#define GPS_CONFIG_REJECT_ACK_CODE 15U

#define RX_FLIGHT_TUNING_MAGIC  0x4654U
#define RX_ACCEL_OFFSET_MAGIC  0x414FU
#define RX_ACCEL_FLAG_CAPTURE_TRIM  0x0001U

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
/* ============================================================
 *                      TELEMETRY LAYOUT
 * ============================================================ */

#define TELEM_ID_STATE    1U
#define TELEM_ID_CONTROL  2U
#define TELEM_ID_GPS      3U
#define TELEM_ID_DEBUG    4U
#define TELEM_ID_CONFIG   5U
#define TELEM_ID_NAV      6U
#define TELEM_ID_GPS_DEBUG 7U
#define TELEM_ID_GPS_COV  8U
#define TELEM_ID_FAULT    10U
#define TELEM_ID_POSHOLD  11U
#define TELEM_ID_STATUS   12U
#define TELEM_ID_DBG_A    17U
#define TELEM_ID_DBG_B    18U
#define TELEM_ID_DBG_C    19U

#define TELEM_DBG_DUTY_SCALE     1000.0f
#define TELEM_DBG_TARGET_SCALE   250.0f
#define TELEM_DBG_ACC_SCALE      400.0f
#define TELEM_DBG_GYRO_SCALE     900.0f

#define TELEM_THRUST_SCALE               100.0f

#define TELEM_GPS_FIX_TYPE_MASK          0x07U
#define TELEM_GPS_FIX_OK                 0x08U
#define TELEM_GPS_LLH_VALID              0x10U

/* ============================================================
 *       PACKET 1 - TRANG THAI BAY (32 BYTE, moi burst)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    uint16_t status_flags;
    uint8_t  ack_code;
    uint16_t ack_seq16;
    uint8_t  mode;
    uint16_t battery_mv;

    int16_t  euler_x;
    int16_t  euler_y;
    int16_t  euler_z;

    int16_t  omega_x;
    int16_t  omega_y;
    int16_t  omega_z;

    int16_t  accel_body_x;
    int16_t  accel_body_y;
    int16_t  accel_body_z;

    uint16_t drone_tick_ms;
    uint8_t  imu_gap_count;
} Packet1_t;

/* ============================================================
 *         PACKET 2 - DIEU KHIEN (32 BYTE, moi burst)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  thrust_sp;
    int16_t  angle_sp_roll;
    int16_t  angle_sp_pitch;

    int16_t  rate_sp_p;
    int16_t  rate_sp_q;
    int16_t  rate_sp_r;

    int16_t  tau_x;
    int16_t  tau_y;
    int16_t  tau_z;

    int16_t  distance;
    uint16_t tof_sample_sequence;
    float    baro_alt;

    int16_t  imu_temp;
    uint8_t  reserved;
} Packet2_t;

/* ============================================================
 *          PACKET 3 - GPS (32 BYTE, slot xoay vong)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  hmsl_mm;

    int16_t  vel_n_mm_s;
    int16_t  vel_e_mm_s;
    int16_t  vel_d_mm_s;

    uint16_t h_acc_cm;
    uint16_t v_acc_cm;
    uint16_t s_acc_mm_s;
    uint16_t pdop_x100;
    uint8_t  num_sv;
    uint8_t  fix;
    uint8_t  update_count;
} Packet3_t;

/* ============================================================
 *         PACKET 4 - DEBUG (32 BYTE, slot xoay vong)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  mag_x;
    int16_t  mag_y;
    int16_t  mag_z;

    int16_t  cf_bias_phi;
    int16_t  cf_bias_theta;

    uint8_t  cf_weight_phi;
    uint8_t  cf_weight_theta;

    /* ============================================================
     *                 Altitude estimator / hold
     * ============================================================ */
    int16_t  alt_h;
    int16_t  alt_v;
    int16_t  alt_z_sp;
    int16_t  alt_vz_sp;
    int16_t  alt_tof_h;
    int16_t  alt_accel_bias;
    uint8_t  alt_flags;
    uint8_t  throttle_stick;
    uint8_t  ctrl_flags;
    uint8_t  alt_reanchor;
    uint8_t  alt_stick_center;
} Packet4_t;

/* ============================================================
 *       PACKET 5 - CAU HINH (32 BYTE, slot xoay vong)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  euler_offset_x;
    int16_t  euler_offset_y;
    uint16_t kf;

    uint8_t  motor_map[4];
    uint8_t  motor_test;
    uint16_t motor_test_duty;

    /* ============================================================
     *         Chan doan (max / RMS tu goi Packet5 truoc)
     * ============================================================ */
    uint16_t imu_overflow;
    uint16_t imu_dropped;
    uint8_t  imu_max_depth;
    uint8_t  loop_max_task;
    uint16_t loop_max_us;
    uint16_t tof_read_max_us;
    uint16_t rf_max_rt;
    uint16_t gyro_vib;
    uint16_t accel_vib;
} Packet5_t;

/* ============================================================
 *          PACKET 6 - NAV (32 BYTE, slot xoay vong)
 * ============================================================ */

#define TELEM_NAV_GPS_OK      0x01U
#define TELEM_NAV_HOME_SET    0x02U
#define TELEM_GPS_CFG_STATUS_MASK   0x0FU
#define TELEM_GPS_CFG_NAV_FROM_PC   0x10U
#define TELEM_GPS_CFG_RX_FROM_PC    0x20U

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    uint8_t  flags;
    uint8_t  fail_reasons;

    int32_t  pos_n_cm;
    int32_t  pos_e_cm;
    int32_t  pos_d_cm;

    /* ============================================================
     *             Cau hinh GPS dang dung (lenh 'GC')
     * ============================================================ */
    uint16_t gps_meas_period_ms;
    uint8_t  gps_gnss_mask;
    uint8_t  gps_dynmodel;
    int8_t   gps_min_elev_deg;
    uint8_t  gps_min_cno_dbhz;
    uint8_t  nav_min_sv;
    uint16_t nav_hacc_on_cm;
    uint16_t nav_hacc_off_cm;
    uint8_t  nav_sacc_max_cm_s;
    uint8_t  gps_cfg_status;
    uint8_t  gps_cfg_count;

    uint8_t  reserved;
} Packet6_t;

/* ============================================================
 *       PACKET 7 - GPS-DEBUG (32 BYTE, slot xoay vong)
 * ============================================================ */

#define TELEM_GPSD_POS_COV_VALID   0x01U
#define TELEM_GPSD_VEL_COV_VALID   0x02U
#define TELEM_GPSD_COV_SAME_EPOCH  0x04U
#define TELEM_GPSD_COV_CFG_SHIFT   3U
#define TELEM_GPSD_COV_CFG_MASK    0x18U
#define TELEM_GPSD_INIT_RESULT_MASK 0x07U
#define TELEM_GPSD_INIT_BAUD_SHIFT  3U
#define TELEM_GPSD_INIT_BAUD_MASK   0x18U
#define TELEM_GPSD_SIGMA_INVALID   0xFFFFU

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    uint32_t itow_ms;
    uint16_t pvt_age_ms;

    uint16_t pos_sig_n_mm;
    uint16_t pos_sig_e_mm;
    uint16_t pos_sig_d_mm;
    int8_t   pos_corr_ne;
    uint16_t vel_sig_n_mm_s;
    uint16_t vel_sig_e_mm_s;
    uint16_t vel_sig_d_mm_s;
    uint8_t  cov_flags;

    uint16_t ubx_ck_errors;
    uint16_t uart_errors;
    uint16_t rx_overflow;
    uint8_t  rx_age_ms;
    uint8_t  init_info;
    uint8_t  nak_count;
} Packet7_t;

/* ============================================================
 *        PACKET 8 - GPS-COV (32 BYTE, slot xoay vong)
 * ============================================================ */

#define TELEM_GPSCOV_RHO_SCALE     10000.0f

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    uint32_t cov_itow_ms;

    uint16_t pos_sig_n_mm;
    uint16_t pos_sig_e_mm;
    uint16_t pos_sig_d_mm;
    int16_t  pos_rho_ne;
    int16_t  pos_rho_nd;
    int16_t  pos_rho_ed;

    uint16_t vel_sig_n_mm_s;
    uint16_t vel_sig_e_mm_s;
    uint16_t vel_sig_d_mm_s;
    int16_t  vel_rho_ne;
    int16_t  vel_rho_nd;
    int16_t  vel_rho_ed;

    uint8_t  cov_flags;
} Packet8_t;

/* ============================================================
 *        PACKET 10 - FAULT (32 BYTE, slot 6 xen ke CONFIG)
 * ============================================================ */

#define TELEM_FAULT_SRC_NONE     0xFFU
#define TELEM_FAULT_ENTRIES      2U

typedef struct __attribute__((packed))
{
    uint8_t  src;
    uint8_t  code;
    uint16_t count;
    uint32_t detail;
    uint32_t last_ms;
} TelemFaultEntry_t;

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    uint32_t latched;
    uint8_t  arm_block;
    TelemFaultEntry_t e[TELEM_FAULT_ENTRIES];
} Packet10_t;

/* ============================================================
 *      PACKET 11 - GPS-HOLD (32 BYTE, slot xoay vong voi P6)
 * ============================================================ */
typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;
    uint8_t  flags;
    uint8_t  why;
    int16_t  err_n_cm;
    int16_t  err_e_cm;
    int32_t  pos_n_cm;
    int32_t  pos_e_cm;
    int16_t  vel_n_mm_s;
    int16_t  vel_e_mm_s;
    int16_t  vsp_n_mm_s;
    int16_t  vsp_e_mm_s;
    int16_t  roll_sp_mrad;
    int16_t  pitch_sp_mrad;
    uint8_t  n_engage;
    uint8_t  n_release;
    uint8_t  n_jump;
} Packet11_t;

/* ============================================================
 *  PACKET 12 - STATUS EKF19 / NGUON TU THE / RC (slot 7 voi P8)
 * ============================================================ */
typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;
    uint8_t  ekf_state;
    uint8_t  ekf_flags;
    uint8_t  ekf_nav;
    uint8_t  ekf_run_id;
    uint16_t ekf_n_nan;
    uint16_t ekf_align_n;
    uint16_t ekf_align_ds;
    uint16_t ekf_n_fallback;
    uint16_t ekf_cpu_max_us;
    uint16_t ekf_cfg_crc;
    uint8_t  att_src;
    uint16_t att_n_switch;
    uint8_t  rc_sw;
    uint8_t  arm_mask;
    uint8_t  health;
    uint8_t  gps_ok;
    uint16_t tv_def_crc;
    uint8_t  reserved[4];
} Packet12_t;

/* ============================================================
 *          DEBUG MODE - DBG A/B/C (32 BYTE, moi burst)
 * ============================================================ */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;
    uint16_t drone_tick_ms;
    uint8_t  mode;
    uint8_t  dbg_flags;
    uint8_t  ack_code;
    uint16_t ack_seq16;

    uint16_t duty[4];
    uint16_t battery_mv;

    float    baro_pa;
    int16_t  baro_temp;
    uint16_t baro_seq;

    uint16_t hb_age_ms;
    uint8_t  imu_gap_count;
    uint8_t  cmd_count;
} PacketDbgA_t;

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  mag_raw[3];
    uint16_t mag_seq;

    int16_t  accel_raw[3];
    int16_t  gyro_raw[3];
    int16_t  imu_temp;

    int16_t  distance;
    uint16_t tof_sample_sequence;
    uint16_t rf_max_rt;
    uint8_t  reserved;
} PacketDbgB_t;

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  euler[3];
    int16_t  mag_filt[3];
    float    baro_filt;
    int16_t  accel_body[3];

    uint8_t  duty_target[4];
    uint16_t status_flags;
    uint8_t  reserved;
} PacketDbgC_t;

typedef struct __attribute__((packed))
{
    PacketDbgA_t a;
    PacketDbgB_t b;
    PacketDbgC_t c;
} DebugFrame96_t;

typedef union
{
    Packet3_t gps;
    Packet4_t debug;
    Packet5_t config;
    Packet6_t nav;
    Packet7_t gps_debug;
    Packet8_t gps_cov;
    Packet10_t fault;
    Packet11_t poshold;
    Packet12_t status;
} TelemetrySlot_t;

typedef struct __attribute__((packed))
{
    Packet1_t       p1;
    Packet2_t       p2;
    TelemetrySlot_t slot;
} TelemetryFrame96_t;

/* ============================================================
 *                         SIZE CHECK
 * ============================================================ */

_Static_assert(sizeof(Packet1_t) == 32, "Packet1 size error");
_Static_assert(sizeof(Packet2_t) == 32, "Packet2 size error");
_Static_assert(sizeof(Packet10_t) == 32, "Packet10 size error");
_Static_assert(sizeof(Packet11_t) == 32, "Packet11 size error");
_Static_assert(sizeof(Packet12_t) == 32, "Packet12 size error");
_Static_assert(sizeof(Packet3_t) == 32, "Packet3 size error");
_Static_assert(sizeof(Packet4_t) == 32, "Packet4 size error");
_Static_assert(sizeof(Packet5_t) == 32, "Packet5 size error");
_Static_assert(sizeof(Packet6_t) == 32, "Packet6 size error");
_Static_assert(sizeof(Packet7_t) == 32, "Packet7 size error");
_Static_assert(sizeof(Packet8_t) == 32, "Packet8 size error");
_Static_assert(sizeof(TelemetrySlot_t) == 32, "Slot size error");
_Static_assert(sizeof(TelemetryFrame96_t) == 96, "Frame size error");
_Static_assert(sizeof(PacketDbgA_t) == 32, "PacketDbgA size error");
_Static_assert(sizeof(PacketDbgB_t) == 32, "PacketDbgB size error");
_Static_assert(sizeof(PacketDbgC_t) == 32, "PacketDbgC size error");
_Static_assert(sizeof(DebugFrame96_t) == 96, "Debug frame size error");
_Static_assert(sizeof(RxPidRateAngle_t) == 42, "RxPidRateAngle size error");
_Static_assert(sizeof(RxPidPosVel_t) == 42, "RxPidPosVel size error");
_Static_assert(sizeof(RxResetSensors_t) == 42, "RxResetSensors size error");

/* ============================================================
 *                          RF24 API
 * ============================================================ */

void NRF24_IRQHandler(void);
DrvStatus_t NRF24_Init(void);
DrvStatus_t NRF24_ResetLink(void);
DrvStatus_t NRF24_Send(void);
void NRF24_BindControlSystem(ControlSystem_t *sys);
bool NRF24_ApplyRxCommand(ControlSystem_t *sys, const uint8_t *payload, uint16_t length);
uint8_t NRF24_IsRateAnglePidReceived(void);
uint16_t NRF24_MaxRtCount(void);
uint16_t NRF24_TxMaxUs(void);
void NRF24_ChainSend(void);

#endif