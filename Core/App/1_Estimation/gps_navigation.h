#ifndef APP_GPS_NAV_H_
#define APP_GPS_NAV_H_

#include <stdint.h>
#include "GPS/gps.h"

/* ============================================================
 * GPS NAV - BUOC A: tinh trang GPS + diem home + vi tri N/E [m]
 * ============================================================ */

#define GPS_NAV_MIN_SV          8U
#define GPS_NAV_HACC_ON_M       2.5f
#define GPS_NAV_HACC_OFF_M      4.0f
#define GPS_NAV_SACC_MAX_M_S    0.5f
#define GPS_NAV_MAX_AGE_MS      300U

#define GPS_NAV_FAIL_NO_FIX     0x01U
#define GPS_NAV_FAIL_FIX_NOT_OK 0x02U
#define GPS_NAV_FAIL_LLH        0x04U
#define GPS_NAV_FAIL_FEW_SV     0x08U
#define GPS_NAV_FAIL_HACC       0x10U
#define GPS_NAV_FAIL_SACC       0x20U
#define GPS_NAV_FAIL_STALE      0x40U

typedef struct {
    uint8_t  gps_ok;
    uint8_t  fail_reasons;

    uint8_t  home_set;
    int32_t  home_lat_e7;
    int32_t  home_lon_e7;
    int32_t  home_hmsl_mm;
    float    m_per_e7_lat;
    float    m_per_e7_lon;

    float    pos_n;
    float    pos_e;
    float    pos_d;
    float    vel_n;
    float    vel_e;
    float    vel_d;

    uint32_t last_update_count;
    uint8_t  was_armed;
} GpsNav_t;

typedef struct {
    uint8_t  min_sv;
    float    hacc_on_m;
    float    hacc_off_m;
    float    sacc_max_m_s;
    uint8_t  from_pc;
} GpsNavConfig_t;

void GpsNav_Update(GpsNav_t *nav, const GPS_Data_t *gps, uint8_t armed);

uint8_t GpsNav_SetConfig(const GpsNavConfig_t *cfg);
const GpsNavConfig_t *GpsNav_GetConfig(void);

#endif
