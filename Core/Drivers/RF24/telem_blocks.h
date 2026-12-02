#ifndef DRIVERS_RF24_TELEM_BLOCKS_H_
#define DRIVERS_RF24_TELEM_BLOCKS_H_

#include <stdint.h>
#include "flight_system.h"
#include "telem_fields.h"

/* ============================================================
 *                 FIELD TELEMETRY: LAYOUT
 * ============================================================ */
#define TB_CONTAINER_ID          20U
#define TB_PAYLOAD_BYTES         30U
#define TB_RECORD_MAX            (TB_PAYLOAD_BYTES - 1U)
#define TB_CONTAINERS            2U
#define TB_MAX_GROUPS            16U
#define TB_ENTRIES_PER_CMD       5U

#define TB_CFG_FLAG_CLEAR        0x01U
#define TB_CFG_FLAG_COMMIT       0x02U

#define TB_PROFILE_LEGACY        0U
#define TB_PROFILE_BLOCKS        1U

#define TB_GRP_IMU               32U
#define TB_GRP_MAG               33U
#define TB_GRP_BARO              34U
#define TB_GRP_GPS_POS           35U
#define TB_GRP_GPS_VEL           36U
#define TB_GRP_TOF               37U
#define TB_GRP_STAT              39U

#define TB_IMU_ACC_SCALE         400.0f
#define TB_IMU_GYRO_SCALE        2000.0f
#define TB_MAG_SCALE             100.0f
#define TB_TEMP_SCALE            100.0f

#define TB_IMU_QUEUE             16U

/* ============================================================
 *                 SENSOR GROUP SAMPLES
 * ============================================================ */
typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  acc[3];
    int16_t  gyro[3];
    int16_t  temp;
} TbImu_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  mag[3];
    int16_t  mag_chip[3];
    uint16_t cal_crc;
} TbMag_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    float    pressure_pa;
    int16_t  temp;
} TbBaro_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint32_t itow_ms;
    int32_t  lat_e7;
    int32_t  lon_e7;
    int32_t  hmsl_mm;
    uint8_t  update_count;
} TbGpsPos_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  update_count;
    int16_t  vel_mm_s[3];
    uint16_t h_acc_mm;
    uint16_t v_acc_mm;
    uint16_t s_acc_mm_s;
    uint16_t pdop_x100;
    uint8_t  num_sv;
    uint8_t  fix;
} TbGpsVel_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    int16_t  distance_mm;
    uint16_t sample_seq;
} TbTof_t;

typedef struct __attribute__((packed))
{
    uint16_t t01;
    uint8_t  profile;
    uint8_t  n_groups;
    uint8_t  cfg_count;
    uint8_t  imu_queue_max;
    uint16_t imu_dropped;
    uint16_t sample_overwritten;
    uint16_t record_deferred;
    uint16_t frames_built;
    uint16_t cfg_crc;
    uint8_t  filter_bypass;
    uint16_t imu_gap;
} TbStat_t;

typedef struct __attribute__((packed))
{
    uint8_t id;
    uint8_t seq_lo;
    uint8_t data[TB_PAYLOAD_BYTES];
} TbContainer_t;

_Static_assert(sizeof(TbImu_t) == 16, "TbImu size");
_Static_assert(sizeof(TbMag_t) == 16, "TbMag size");
_Static_assert(sizeof(TbBaro_t) == 8, "TbBaro size");
_Static_assert(sizeof(TbGpsPos_t) == 19, "TbGpsPos size");
_Static_assert(sizeof(TbGpsVel_t) == 19, "TbGpsVel size");
_Static_assert(sizeof(TbTof_t) == 6, "TbTof size");
_Static_assert(sizeof(TbStat_t) == 19, "TbStat size");
_Static_assert(sizeof(TbContainer_t) == 32, "TbContainer size");

typedef uint8_t (*TbLegacyBuilder_t)(uint8_t packet_id, uint8_t out[32], uint16_t seq);

/* ============================================================
 *                           API
 * ============================================================ */
uint8_t TelemBlocks_ConfigChunk(uint8_t profile, uint8_t flags, uint8_t n, const int16_t *vals);
uint8_t TelemBlocks_Profile(void);

void TelemBlocks_OnGyro(const IMU_Data_t *imu);
void TelemBlocks_OnAccel(const IMU_Data_t *imu);
void TelemBlocks_OnMag(const IMU_Data_t *imu);
void TelemBlocks_OnBaro(const Baro_Data_t *baro);
void TelemBlocks_OnGps(const GPS_Data_t *gps);
void TelemBlocks_OnTof(int16_t distance_mm, uint16_t sample_seq);

void TelemBlocks_Pack(TbContainer_t out[TB_CONTAINERS], uint16_t seq,
                      const ControlSystem_t *sys, TbLegacyBuilder_t legacy);

#endif
