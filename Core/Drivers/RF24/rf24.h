#ifndef DRIVERS_RF24_H_
#define DRIVERS_RF24_H_

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"
#include "controller_main.h"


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
/* bit 8..11 : so lan reset sensor tu luc boot (mod 16)
 * bit 12..13: nguon reset sensor gan nhat (ResetSource_t: 0 boot, 1 USER button, 2 PC)
 * bit 14..15: ly do boot MCU (BootReason_t: 0 nguon, 1 nut RESET/NRST, 2 SW, 3 watchdog) */
#define TELEM_STATUS_RESET_COUNT_SHIFT   8U
#define TELEM_STATUS_RESET_SOURCE_SHIFT  12U
#define TELEM_STATUS_BOOT_REASON_SHIFT   14U
/* Lenh RESET ALL (RX_RESET_SENSORS_MAGIC): ack code 5 */
#define RESET_SENSORS_ACK_CODE           5U

/* Packet1.cf_weight_*: trong so tin accel CF [0..1] * TELEM_CF_WEIGHT_SCALE (uint8) */
#define TELEM_CF_WEIGHT_SCALE            255.0f
/* Packet3.cf_bias_*: bias gyro hoc online [rad/s] * TELEM_CF_BIAS_SCALE (int16,
 * 1e-5 rad/s / LSB, +-0.327 rad/s > CF_BIAS_MAX_RAD_S) */
#define TELEM_CF_BIAS_SCALE              100000.0f
/* Packet3.mag_*: [uT] * TELEM_MAG_SCALE (int16, 0.01 uT / LSB, +-327 uT) */
#define TELEM_MAG_SCALE                  100.0f
/* Packet3.kf: KF dang dung [N/(rad/s)^2] * TELEM_KF_SCALE (uint16, 1e-8 / LSB) */
#define TELEM_KF_SCALE                   1.0e8f

/* He so int16 cua telemetry: gia tri = int16 / TELEM_SCALE (0.001 / LSB, +-32.767) */
#define TELEM_SCALE                      1000.0f

/* Goi RX_RESET_SENSORS_ID voi values[0] = magic nay: tham so bo loc
 *  values[1] = gyro LPF cutoff [Hz] * 10   values[2] = accel LPF cutoff [Hz] * 10
 *  values[3] = (1 - CF alpha tren dat) * 1e6 (uint16)
 *  values[4] = (1 - CF alpha khi bay) * 1e6 (uint16)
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
 * PACKET 1 (32 BYTE)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t  u_esc_fl;      /* * TELEM_SCALE */
    int16_t  u_esc_fr;
    int16_t  u_esc_bl;
    int16_t  u_esc_br;

    float omega_body_x;     /* rad/s */
    float omega_body_y;
    float omega_body_z;

    uint16_t status_flags;  /* TELEM_STATUS_* */
    float   battery;        /* V */

    uint8_t cf_weight_phi;  /* trong so accel CF roll  * TELEM_CF_WEIGHT_SCALE */
    uint8_t cf_weight_theta;/* trong so accel CF pitch * TELEM_CF_WEIGHT_SCALE */

    uint8_t reserved;       /* 0xA0 | g_last_pid_code */

} Packet1_t;

/* =========================================================
 * PACKET 2 (32 BYTE)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t angle_sp_roll;  /* rad * TELEM_SCALE */
    int16_t angle_sp_pitch;
    int16_t distance;       /* mm */

    int16_t euler_x;        /* rad * TELEM_SCALE */
    int16_t euler_y;
    int16_t euler_z;

    int16_t accel_body_x;   /* m/s^2 * TELEM_SCALE */
    int16_t accel_body_y;
    int16_t accel_body_z;

    uint16_t tof_sample_sequence; /* sample count, reset epoch, latest-sample validity */

    float thrust_sp;        /* N */
    float baro_pressure;

    uint8_t reserved;       /* g_last_pid_seq16 byte thap */

} Packet2_t;

/* =========================================================
 * PACKET 3 (32 BYTE)
 * ========================================================= */

typedef struct __attribute__((packed))
{
    uint8_t  id;
    uint16_t sequence;

    int16_t sp_p;           /* rate_sp rad/s * TELEM_SCALE */
    int16_t sp_q;
    int16_t sp_r;

    int16_t tau_x;          /* N*m * TELEM_SCALE */
    int16_t tau_y;
    int16_t tau_z;

    int16_t euler_offset_x; /* deg * TELEM_SCALE (= -trim) */
    int16_t euler_offset_y;

    int16_t mag_x;          /* uT * TELEM_MAG_SCALE */
    int16_t mag_y;
    int16_t mag_z;

    int16_t cf_bias_phi;    /* rad/s * TELEM_CF_BIAS_SCALE */
    int16_t cf_bias_theta;
    uint16_t kf;            /* KF * TELEM_KF_SCALE */

    uint8_t reserved;       /* g_last_pid_seq16 byte cao */

} Packet3_t;
typedef struct __attribute__((packed))
{
    Packet1_t p1;
    Packet2_t p2;
    Packet3_t p3;

} TelemetryFrame96_t;

/* =========================================================
 * SIZE CHECK
 * ========================================================= */

_Static_assert(sizeof(Packet1_t) == 32, "Packet1 size error");
_Static_assert(sizeof(Packet2_t) == 32, "Packet2 size error");
_Static_assert(sizeof(Packet3_t) == 32, "Packet3 size error");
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

#endif