#ifndef APP_GPS_NAV_H_
#define APP_GPS_NAV_H_

#include <stdint.h>
#include "GPS/gps.h"

/* =========================================================
 * GPS NAV - BUOC A: tinh trang GPS + diem home + vi tri N/E [m]
 *
 *  gps_ok = 1 khi TAT CA dieu kien dat:
 *    fix 3D, gnssFixOK, lat/lon hop le, du ve tinh, hAcc nho,
 *    sAcc nho, goi NAV-PVT moi.
 *  hAcc co tre: bat khi <= GPS_NAV_HACC_ON_M, tat khi > GPS_NAV_HACC_OFF_M.
 *
 *  Home: chup lan dau gps_ok (de cam drone di bo test duoc khi chua ARM),
 *        chup lai moi lan ARM (roi SAFETY).
 *  N/E: met so voi home, xap xi mat phang (sai so khong dang ke trong vai km).
 *       Tru 2 so int32 (1e-7 deg) TRUOC roi moi doi sang float.
 * ========================================================= */

/* Gia tri mac dinh; PC doi luc chay bang lenh 'GC' (GpsNav_SetConfig) */
#define GPS_NAV_MIN_SV          8U
#define GPS_NAV_HACC_ON_M       2.5f    /* bat gps_ok khi hAcc <= */
#define GPS_NAV_HACC_OFF_M      4.0f    /* tat gps_ok khi hAcc >  */
#define GPS_NAV_SACC_MAX_M_S    0.5f
/* Mat goi khi > max(GPS_NAV_MAX_AGE_MS, 3 chu ky do) khong co NAV-PVT */
#define GPS_NAV_MAX_AGE_MS      300U

/* Ly do gps_ok = 0 (bitmask, gui len PC) */
#define GPS_NAV_FAIL_NO_FIX     0x01U   /* fix_type < 3 */
#define GPS_NAV_FAIL_FIX_NOT_OK 0x02U   /* gnssFixOK = 0 */
#define GPS_NAV_FAIL_LLH        0x04U   /* lat/lon/hMSL khong hop le */
#define GPS_NAV_FAIL_FEW_SV     0x08U   /* num_sv < GPS_NAV_MIN_SV */
#define GPS_NAV_FAIL_HACC       0x10U   /* hAcc lon */
#define GPS_NAV_FAIL_SACC       0x20U   /* sAcc lon */
#define GPS_NAV_FAIL_STALE      0x40U   /* mat goi NAV-PVT */

typedef struct {
    uint8_t  gps_ok;
    uint8_t  fail_reasons;      /* GPS_NAV_FAIL_* */

    uint8_t  home_set;
    int32_t  home_lat_e7;
    int32_t  home_lon_e7;
    int32_t  home_hmsl_mm;
    float    m_per_e7_lat;      /* [m] 1 don vi lat_e7 */
    float    m_per_e7_lon;      /* [m] 1 don vi lon_e7 (nhan cos(lat_home)) */

    float    pos_n;             /* [m] Bac so voi home (GPS tho) */
    float    pos_e;             /* [m] Dong so voi home */
    float    pos_d;             /* [m] xuong so voi home (theo hMSL) */
    float    vel_n;             /* [m/s] van toc GPS */
    float    vel_e;
    float    vel_d;

    uint32_t last_update_count; /* update_count cua NAV-PVT da xu ly */
    uint8_t  was_armed;
} GpsNav_t;

typedef struct {
    uint8_t  min_sv;
    float    hacc_on_m;         /* bat gps_ok khi hAcc <= */
    float    hacc_off_m;        /* tat gps_ok khi hAcc >  (>= hacc_on_m) */
    float    sacc_max_m_s;
    uint8_t  from_pc;           /* 1 = da nhan tu PC (0 = mac dinh luc boot) */
} GpsNavConfig_t;

/* Goi moi khi co NAV-PVT moi va dinh ky (10 Hz) de kiem tra mat goi.
 * armed = 1 khi mode khac SAFETY. */
void GpsNav_Update(GpsNav_t *nav, const GPS_Data_t *gps, uint8_t armed);

/* 0 = gia tri ngoai gioi han (khong doi gi) */
uint8_t GpsNav_SetConfig(const GpsNavConfig_t *cfg);
const GpsNavConfig_t *GpsNav_GetConfig(void);

#endif /* APP_GPS_NAV_H_ */
