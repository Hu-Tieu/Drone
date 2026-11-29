#include "1_Estimation/gps_navigation.h"
#include "stm32f4xx_hal.h"
#include <math.h>

#define EARTH_RADIUS_M   6371000.0f
#define DEG2RAD          0.017453292519943295f

static void gps_nav_set_home(GpsNav_t *nav, const GPS_Data_t *gps)
{
    const float lat_rad = (float)gps->lat_e7 * 1e-7f * DEG2RAD;

    nav->home_lat_e7 = gps->lat_e7;
    nav->home_lon_e7 = gps->lon_e7;
    nav->home_hmsl_mm = gps->hmsl_mm;
    /* 1e-7 deg -> rad -> m tren mat cau */
    nav->m_per_e7_lat = 1e-7f * DEG2RAD * EARTH_RADIUS_M;
    nav->m_per_e7_lon = nav->m_per_e7_lat * cosf(lat_rad);
    nav->home_set = 1U;
}

static GpsNavConfig_t nav_cfg = {
    .min_sv       = GPS_NAV_MIN_SV,
    .hacc_on_m    = GPS_NAV_HACC_ON_M,
    .hacc_off_m   = GPS_NAV_HACC_OFF_M,
    .sacc_max_m_s = GPS_NAV_SACC_MAX_M_S,
    .from_pc      = 0U,
};

uint8_t GpsNav_SetConfig(const GpsNavConfig_t *cfg)
{
    if (cfg == NULL)
        return 0U;
    if ((cfg->min_sv < 4U) || (cfg->min_sv > 40U))
        return 0U;
    if ((cfg->hacc_on_m < 0.1f) || (cfg->hacc_on_m > 50.0f) ||
        (cfg->hacc_off_m < cfg->hacc_on_m) || (cfg->hacc_off_m > 50.0f))
        return 0U;
    if ((cfg->sacc_max_m_s < 0.05f) || (cfg->sacc_max_m_s > 2.55f))
        return 0U;
    nav_cfg = *cfg;
    nav_cfg.from_pc = 1U;
    return 1U;
}

const GpsNavConfig_t *GpsNav_GetConfig(void)
{
    return &nav_cfg;
}

static uint8_t gps_nav_check(GpsNav_t *nav, const GPS_Data_t *gps)
{
    uint8_t fail = 0U;
    const float h_acc_m = (float)gps->h_acc_mm * 0.001f;
    const float s_acc_m_s = (float)gps->s_acc_mm_s * 0.001f;
    /* Tre: dang ok thi chiu duoc hAcc toi OFF, dang khong ok phai xuong duoi ON */
    const float h_acc_lim = (nav->gps_ok != 0U) ? nav_cfg.hacc_off_m : nav_cfg.hacc_on_m;
    /* Rate thap (vd 2 Hz) -> 300 ms la qua ngan: cho 3 chu ky do */
    uint32_t max_age_ms = 3U * (uint32_t)GPS_GetConfig()->meas_period_ms;
    if (max_age_ms < GPS_NAV_MAX_AGE_MS)
        max_age_ms = GPS_NAV_MAX_AGE_MS;

    if (gps->fix_type < 3U)                      fail |= GPS_NAV_FAIL_NO_FIX;
    if (gps->fix_ok == 0U)                       fail |= GPS_NAV_FAIL_FIX_NOT_OK;
    if (gps->llh_valid == 0U)                    fail |= GPS_NAV_FAIL_LLH;
    if (gps->num_sv < nav_cfg.min_sv)            fail |= GPS_NAV_FAIL_FEW_SV;
    if (h_acc_m > h_acc_lim)                     fail |= GPS_NAV_FAIL_HACC;
    if (s_acc_m_s > nav_cfg.sacc_max_m_s)        fail |= GPS_NAV_FAIL_SACC;
    if ((gps->update_count == 0U) ||
        ((HAL_GetTick() - gps->rx_tick) > max_age_ms))
                                                 fail |= GPS_NAV_FAIL_STALE;
    return fail;
}

void GpsNav_Update(GpsNav_t *nav, const GPS_Data_t *gps, uint8_t armed)
{
    if ((nav == NULL) || (gps == NULL))
        return;

    nav->fail_reasons = gps_nav_check(nav, gps);
    nav->gps_ok = (uint8_t)(nav->fail_reasons == 0U);

    /* ARM moi (roi SAFETY) -> chup lai home o vi tri cat canh */
    if ((armed != 0U) && (nav->was_armed == 0U))
        nav->home_set = 0U;
    nav->was_armed = armed;

    if (nav->gps_ok == 0U)
        return;

    if (nav->home_set == 0U)
        gps_nav_set_home(nav, gps);

    /* Chi tinh lai khi co NAV-PVT moi */
    if (gps->update_count == nav->last_update_count)
        return;
    nav->last_update_count = gps->update_count;

    /* Hieu int32 truoc (khong mat do chinh xac), roi moi doi sang met */
    nav->pos_n = (float)(gps->lat_e7 - nav->home_lat_e7) * nav->m_per_e7_lat;
    nav->pos_e = (float)(gps->lon_e7 - nav->home_lon_e7) * nav->m_per_e7_lon;
    nav->pos_d = -(float)(gps->hmsl_mm - nav->home_hmsl_mm) * 0.001f;
    nav->vel_n = (float)gps->vel_n_mm_s * 0.001f;
    nav->vel_e = (float)gps->vel_e_mm_s * 0.001f;
    nav->vel_d = (float)gps->vel_d_mm_s * 0.001f;
}
