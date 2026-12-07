#include "telem_blocks.h"
#include "telem_vars.h"
#include "rf24.h"
#include "main.h"
#include "1_Estimation/sensor_prefilter.h"
#include "6_Runtime/task_table.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "Lib/quat.h"
#include <math.h>
#include <string.h>

/* ============================================================
 *                         STATE
 * ============================================================ */
typedef struct {
    const TbGroupDef_t *def;
    uint32_t mask;
    uint8_t rate;
    uint8_t size;
    uint8_t pending;
    uint8_t counter;
    uint8_t decim;
} TbEntry_t;

static TbEntry_t g_entries[TB_MAX_GROUPS];
static uint8_t g_n_entries = 0U;
static TbEntry_t g_stage[TB_MAX_GROUPS];
static uint8_t g_stage_n = 0U;
static uint8_t g_profile = TB_PROFILE_LEGACY;
static uint8_t g_cfg_count = 0U;
static uint16_t g_cfg_crc = 0U;

static TbImu_t g_imu_q[TB_IMU_QUEUE];
static uint8_t g_imu_head = 0U;
static uint8_t g_imu_count = 0U;
static uint8_t g_imu_queue_max = 0U;

static TbEkfInnov_t g_innov_q[TB_INNOV_QUEUE];
static uint8_t g_innov_head = 0U;
static uint8_t g_innov_count = 0U;
static uint16_t g_innov_lost = 0U;

static TbMag_t g_mag;
static TbBaro_t g_baro;
static TbGpsPos_t g_gps_pos;
static TbGpsVel_t g_gps_vel;
static TbGpsCov_t g_gps_cov;
static TbTof_t g_tof;
static uint32_t g_last_gps_count = 0xFFFFFFFFU;
static uint32_t g_last_cov_count = 0U;

static uint16_t g_imu_dropped = 0U;
static uint16_t g_sample_overwritten = 0U;
static uint16_t g_record_deferred = 0U;
static uint16_t g_frames_built = 0U;

/* ============================================================
 *                        HELPERS
 * ============================================================ */
uint32_t TelemBlocks_Tick01(void)
{
    uint32_t ms, val;
    do {
        ms = HAL_GetTick();
        val = SysTick->VAL;
    } while (ms != HAL_GetTick());
    const uint32_t load = SysTick->LOAD + 1U;
    const uint32_t frac = ((load - 1U - val) * 10U) / load;
    return ms * 10U + frac;
}

uint32_t TelemBlocks_Tick01FromCyc(uint32_t t_cyc)
{
    const uint32_t cyc_per_01ms = SystemCoreClock / 10000U;
    const uint32_t age = (DWT->CYCCNT - t_cyc) / cyc_per_01ms;
    return TelemBlocks_Tick01() - age;
}

static uint16_t tb_now01(void)
{
    return (uint16_t)TelemBlocks_Tick01();
}

static uint16_t tb_u16f(float v, float scale)
{
    const float s = v * scale;
    if (!(s >= 0.0f))
        return 0U;
    return (s > 65535.0f) ? 65535U : (uint16_t)s;
}

static int16_t tb_i16(float v, float scale)
{
    float s = v * scale;
    if (s > 32767.0f) s = 32767.0f;
    if (s < -32768.0f) s = -32768.0f;
    return (int16_t)s;
}

static uint16_t tb_u16(uint32_t v)
{
    return (v > 65535U) ? 65535U : (uint16_t)v;
}

static int16_t tb_i16_i32(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static void tb_inc(uint16_t *c)
{
    if (*c < 0xFFFFU)
        (*c)++;
}

static const TbGroupDef_t *tb_def(uint8_t id)
{
    for (uint8_t i = 0U; i < TB_N_GROUPS; i++)
        if (TB_GROUP_DEFS[i].id == id)
            return &TB_GROUP_DEFS[i];
    return NULL;
}

static TbEntry_t *tb_find(uint8_t id)
{
    for (uint8_t i = 0U; i < g_n_entries; i++)
        if (g_entries[i].def->id == id)
            return &g_entries[i];
    return NULL;
}

static uint32_t tb_forced_mask(const TbGroupDef_t *d)
{
    if (d->full_only != 0U)
        return (d->n_fields >= 32U) ? 0xFFFFFFFFU : ((1UL << d->n_fields) - 1UL);
    return (d->has_time != 0U) ? 1UL : 0UL;
}

static uint8_t tb_record_size(const TbGroupDef_t *d, uint32_t mask)
{
    uint8_t n = 0U;
    for (uint8_t i = 0U; i < d->n_fields; i++)
        if ((mask >> i) & 1UL)
            n = (uint8_t)(n + d->sizes[i]);
    return n;
}

static uint8_t tb_pack_fields(const TbGroupDef_t *d, uint32_t mask, const uint8_t *src, uint8_t *dst)
{
    uint8_t off = 0U;
    uint8_t len = 0U;
    for (uint8_t i = 0U; i < d->n_fields; i++)
    {
        const uint8_t sz = d->sizes[i];
        if ((mask >> i) & 1UL)
        {
            memcpy(&dst[len], &src[off], sz);
            len = (uint8_t)(len + sz);
        }
        off = (uint8_t)(off + sz);
    }
    return len;
}

static uint8_t tb_take(TbEntry_t *e)
{
    if (e == NULL)
        return 0U;
    const uint8_t n = (e->rate == 0U) ? 1U : e->rate;
    e->decim++;
    if (e->decim >= n)
    {
        e->decim = 0U;
        return 1U;
    }
    return 0U;
}

static uint16_t tb_cfg_crc(const TbEntry_t *t, uint8_t n)
{
    uint16_t crc = 0U;
    for (uint8_t i = 0U; i < n; i++)
    {
        const uint8_t b[6] = { t[i].def->id, t[i].rate,
                               (uint8_t)(t[i].mask & 0xFFU), (uint8_t)((t[i].mask >> 8) & 0xFFU),
                               (uint8_t)((t[i].mask >> 16) & 0xFFU), (uint8_t)((t[i].mask >> 24) & 0xFFU) };
        for (uint8_t k = 0U; k < 6U; k++)
            crc = (uint16_t)(crc * 31U + b[k]);
    }
    return crc;
}

/* ============================================================
 *                      CONFIGURATION
 * ============================================================ */
uint8_t TelemBlocks_ConfigChunk(uint8_t profile, uint8_t flags, uint8_t n, const int16_t *vals)
{
    if ((profile > TB_PROFILE_BLOCKS) || (n > TB_ENTRIES_PER_CMD) || ((n > 0U) && (vals == NULL)))
        return 0U;

    if ((flags & TB_CFG_FLAG_CLEAR) != 0U)
        g_stage_n = 0U;

    for (uint8_t i = 0U; i < n; i++)
    {
        const uint16_t head = (uint16_t)vals[3U * i];
        const uint32_t mask = (uint32_t)(uint16_t)vals[3U * i + 1U] |
                              ((uint32_t)(uint16_t)vals[3U * i + 2U] << 16);
        const TbGroupDef_t *d = tb_def((uint8_t)(head >> 8));
        if (d == NULL)
            return 0U;
        const uint32_t valid = (d->n_fields >= 32U) ? 0xFFFFFFFFU : ((1UL << d->n_fields) - 1UL);
        const uint32_t m = (mask & valid) | tb_forced_mask(d);
        const uint8_t size = tb_record_size(d, m);
        if ((size == 0U) || (size > TB_RECORD_MAX))
            return 0U;

        uint8_t slot = g_stage_n;
        for (uint8_t j = 0U; j < g_stage_n; j++)
            if (g_stage[j].def == d)
                slot = j;
        if (slot >= TB_MAX_GROUPS)
            return 0U;
        g_stage[slot].def = d;
        g_stage[slot].mask = m;
        g_stage[slot].rate = (uint8_t)(head & 0xFFU);
        g_stage[slot].size = size;
        g_stage[slot].pending = 0U;
        g_stage[slot].counter = 0U;
        g_stage[slot].decim = 0U;
        if (slot == g_stage_n)
            g_stage_n++;
    }

    if ((flags & TB_CFG_FLAG_COMMIT) != 0U)
    {
        memcpy(g_entries, g_stage, sizeof(TbEntry_t) * g_stage_n);
        g_n_entries = (profile == TB_PROFILE_BLOCKS) ? g_stage_n : 0U;
        g_profile = profile;
        g_cfg_count++;
        g_cfg_crc = tb_cfg_crc(g_entries, g_n_entries);
        g_imu_count = 0U;
        g_imu_head = 0U;
        g_imu_queue_max = 0U;
        g_innov_count = 0U;
        g_innov_head = 0U;
        g_innov_lost = 0U;
        g_imu_dropped = g_sample_overwritten = g_record_deferred = 0U;
    }
    return 1U;
}

uint8_t TelemBlocks_Profile(void)
{
    return g_profile;
}

/* ============================================================
 *                     SAMPLE CAPTURE
 * ============================================================ */
static void tb_mark(uint8_t id)
{
    TbEntry_t *e = tb_find(id);
    if (e == NULL)
        return;
    if (e->pending)
        tb_inc(&g_sample_overwritten);
    e->pending = 1U;
}

void TelemBlocks_OnAccel(const IMU_Data_t *imu, uint32_t t01, const float gm[3])
{
    if (g_profile != TB_PROFILE_BLOCKS)
        return;
    if (tb_take(tb_find(TB_GRP_IMU)) == 0U)
        return;

    if (g_imu_count >= TB_IMU_QUEUE)
    {
        g_imu_head = (uint8_t)((g_imu_head + 1U) % TB_IMU_QUEUE);
        g_imu_count--;
        tb_inc(&g_imu_dropped);
    }
    TbImu_t *s = &g_imu_q[(g_imu_head + g_imu_count) % TB_IMU_QUEUE];
    s->t01 = (uint16_t)t01;
    s->acc[0] = tb_i16(imu->ax, TB_IMU_ACC_SCALE);
    s->acc[1] = tb_i16(imu->ay, TB_IMU_ACC_SCALE);
    s->acc[2] = tb_i16(imu->az, TB_IMU_ACC_SCALE);
    s->gyro[0] = tb_i16(gm[0], TB_IMU_GYRO_SCALE);
    s->gyro[1] = tb_i16(gm[1], TB_IMU_GYRO_SCALE);
    s->gyro[2] = tb_i16(gm[2], TB_IMU_GYRO_SCALE);
    s->temp = tb_i16(imu->temp_c, TB_TEMP_SCALE);
    g_imu_count++;
    if (g_imu_count > g_imu_queue_max)
        g_imu_queue_max = g_imu_count;
}

void TelemBlocks_OnMag(const IMU_Data_t *imu, uint32_t t01)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (tb_take(tb_find(TB_GRP_MAG)) == 0U))
        return;
    g_mag.t01 = (uint16_t)t01;
    g_mag.mag[0] = tb_i16(imu->mx, TB_MAG_SCALE);
    g_mag.mag[1] = tb_i16(imu->my, TB_MAG_SCALE);
    g_mag.mag[2] = tb_i16(imu->mz, TB_MAG_SCALE);
    g_mag.mag_chip[0] = tb_i16(imu->mag_chip[0], TB_MAG_SCALE);
    g_mag.mag_chip[1] = tb_i16(imu->mag_chip[1], TB_MAG_SCALE);
    g_mag.mag_chip[2] = tb_i16(imu->mag_chip[2], TB_MAG_SCALE);
    g_mag.cal_crc = IMU_MagCalCrc();
    tb_mark(TB_GRP_MAG);
}

void TelemBlocks_OnBaro(const Baro_Data_t *baro, uint32_t t01)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (tb_take(tb_find(TB_GRP_BARO)) == 0U))
        return;
    g_baro.t01 = (uint16_t)t01;
    g_baro.pressure_pa = baro->pressure;
    g_baro.temp = tb_i16(baro->temperature, TB_TEMP_SCALE);
    tb_mark(TB_GRP_BARO);
}

void TelemBlocks_OnGps(const GPS_Data_t *g, uint32_t t01_now)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (g->update_count == g_last_gps_count))
        return;
    g_last_gps_count = g->update_count;
    const uint16_t t01 = (uint16_t)t01_now;
    const uint8_t ucnt = (uint8_t)(g->update_count & 0xFFU);

    if (tb_take(tb_find(TB_GRP_GPS_POS)) != 0U)
    {
        g_gps_pos.t01 = t01;
        g_gps_pos.itow_ms = g->itow_ms;
        g_gps_pos.lat_e7 = g->lat_e7;
        g_gps_pos.lon_e7 = g->lon_e7;
        g_gps_pos.hmsl_mm = g->hmsl_mm;
        g_gps_pos.update_count = ucnt;
        tb_mark(TB_GRP_GPS_POS);
    }
    if (tb_take(tb_find(TB_GRP_GPS_VEL)) != 0U)
    {
        g_gps_vel.t01 = t01;
        g_gps_vel.update_count = ucnt;
        g_gps_vel.vel_mm_s[0] = tb_i16_i32(g->vel_n_mm_s);
        g_gps_vel.vel_mm_s[1] = tb_i16_i32(g->vel_e_mm_s);
        g_gps_vel.vel_mm_s[2] = tb_i16_i32(g->vel_d_mm_s);
        g_gps_vel.h_acc_mm = tb_u16(g->h_acc_mm);
        g_gps_vel.v_acc_mm = tb_u16(g->v_acc_mm);
        g_gps_vel.s_acc_mm_s = tb_u16(g->s_acc_mm_s);
        g_gps_vel.pdop_x100 = g->pdop_x100;
        g_gps_vel.num_sv = g->num_sv;
        g_gps_vel.fix = (uint8_t)((g->fix_type & TELEM_GPS_FIX_TYPE_MASK) |
                                  (g->fix_ok ? TELEM_GPS_FIX_OK : 0U) |
                                  (g->llh_valid ? TELEM_GPS_LLH_VALID : 0U));
        tb_mark(TB_GRP_GPS_VEL);
    }
}

static uint16_t tb_cov_sig(float var)
{
    if (!(var >= 0.0f))
        return TB_GPS_SIG_INVALID;
    const float s = sqrtf(var) * 1000.0f + 0.5f;
    return (s >= 65534.0f) ? 65534U : (uint16_t)s;
}

static int8_t tb_cov_rho(float cov, float var_i, float var_j)
{
    const float den = var_i * var_j;
    if (!(den > 0.0f) || !(cov == cov))
        return 0;
    float r = cov / sqrtf(den);
    r = (r > 1.0f) ? 1.0f : ((r < -1.0f) ? -1.0f : r);
    return (int8_t)lroundf(r * TB_GPS_RHO_SCALE);
}

static void tb_cov_pack(const float c[6], uint8_t valid, uint16_t sig[3], int8_t rho[3])
{
    sig[0] = valid ? tb_cov_sig(c[0]) : TB_GPS_SIG_INVALID;
    sig[1] = valid ? tb_cov_sig(c[3]) : TB_GPS_SIG_INVALID;
    sig[2] = valid ? tb_cov_sig(c[5]) : TB_GPS_SIG_INVALID;
    rho[0] = valid ? tb_cov_rho(c[1], c[0], c[3]) : 0;
    rho[1] = valid ? tb_cov_rho(c[2], c[0], c[5]) : 0;
    rho[2] = valid ? tb_cov_rho(c[4], c[3], c[5]) : 0;
}

void TelemBlocks_OnGpsCov(const GPS_Data_t *g, uint32_t t01)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (g->cov_update_count == g_last_cov_count))
        return;
    g_last_cov_count = g->cov_update_count;
    if (tb_take(tb_find(TB_GRP_GPS_COV)) == 0U)
        return;

    uint16_t sig[3];
    int8_t rho[3];
    g_gps_cov.t01 = (uint16_t)t01;
    g_gps_cov.itow_ms = g->cov_itow_ms;
    tb_cov_pack(g->pos_cov, g->pos_cov_valid, sig, rho);
    memcpy(g_gps_cov.pos_sig_mm, sig, sizeof(sig));
    memcpy(g_gps_cov.pos_rho, rho, sizeof(rho));
    tb_cov_pack(g->vel_cov, g->vel_cov_valid, sig, rho);
    memcpy(g_gps_cov.vel_sig_mm_s, sig, sizeof(sig));
    memcpy(g_gps_cov.vel_rho, rho, sizeof(rho));
    g_gps_cov.valid = (uint8_t)((g->pos_cov_valid ? TELEM_GPSD_POS_COV_VALID : 0U) |
                                (g->vel_cov_valid ? TELEM_GPSD_VEL_COV_VALID : 0U));
    tb_mark(TB_GRP_GPS_COV);
}

void TelemBlocks_OnTof(int16_t distance_mm, uint16_t sample_seq, uint32_t t01, const TofQuality_t *q)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (tb_take(tb_find(TB_GRP_TOF)) == 0U))
        return;
    g_tof.t01 = (uint16_t)t01;
    g_tof.distance_mm = distance_mm;
    g_tof.sample_seq = sample_seq;
    g_tof.sigma_x10 = q->sigma_x10;
    g_tof.signal_x10 = q->signal_x10;
    g_tof.ambient_x100 = q->ambient_x100;
    g_tof.status = q->status;
    g_tof.n_targets = q->n_targets;
    tb_mark(TB_GRP_TOF);
}

void TelemBlocks_OnInsUpd(uint32_t t01, const InsUpd_t *u, uint8_t n, const uint16_t *reject_run)
{
    if ((g_profile != TB_PROFILE_BLOCKS) || (tb_find(TB_GRP_EKF_INNOV) == NULL))
        return;
    for (uint8_t i = 0U; i < n; i++)
    {
        if (g_innov_count >= TB_INNOV_QUEUE)
        {
            g_innov_head = (uint8_t)((g_innov_head + 1U) % TB_INNOV_QUEUE);
            g_innov_count--;
            tb_inc(&g_innov_lost);
        }
        TbEkfInnov_t *r = &g_innov_q[(g_innov_head + g_innov_count) % TB_INNOV_QUEUE];
        const uint16_t rr = reject_run[u[i].kind];
        r->t01 = (uint16_t)t01;
        r->code = (uint8_t)((u[i].kind & 0x0FU) | ((u[i].axis & 0x03U) << 4) |
                            (u[i].accepted ? 0x40U : 0U) | (u[i].reset ? 0x80U : 0U));
        r->y = u[i].y;
        r->sqrt_s = u[i].sqrtS;
        r->ratio_x100 = tb_u16f(u[i].test_ratio, 100.0f);
        r->reject_run = (rr > 255U) ? 255U : (uint8_t)rr;
        g_innov_count++;
    }
}

/* ============================================================
 *                         PACKING
 * ============================================================ */
typedef struct {
    TbContainer_t *c;
    uint8_t used[TB_CONTAINERS];
} TbPacker_t;

static uint8_t tb_put(TbPacker_t *p, const TbEntry_t *e, const void *src)
{
    for (uint8_t k = 0U; k < TB_CONTAINERS; k++)
    {
        if ((uint8_t)(p->used[k] + 1U + e->size) <= TB_PAYLOAD_BYTES)
        {
            uint8_t *dst = &p->c[k].data[p->used[k]];
            dst[0] = e->def->id;
            (void)tb_pack_fields(e->def, e->mask, (const uint8_t *)src, &dst[1]);
            p->used[k] = (uint8_t)(p->used[k] + 1U + e->size);
            return 1U;
        }
    }
    tb_inc(&g_record_deferred);
    return 0U;
}

static const void *tb_sensor_src(uint8_t id)
{
    switch (id)
    {
    case TB_GRP_MAG:     return &g_mag;
    case TB_GRP_BARO:    return &g_baro;
    case TB_GRP_GPS_POS: return &g_gps_pos;
    case TB_GRP_GPS_VEL: return &g_gps_vel;
    case TB_GRP_GPS_COV: return &g_gps_cov;
    case TB_GRP_TOF:     return &g_tof;
    default:             return NULL;
    }
}

static uint8_t tb_put_ekf(TbPacker_t *p, const TbEntry_t *e)
{
    const InsAppStatus_t *st = InsApp_Status();
    const InsHz_t *h = InsApp_Horizon();
    const InsEkf_t *k = &h->ekf;
    const uint16_t t = (uint16_t)h->t_ekf;
    const uint32_t cyc_us = SystemCoreClock / 1000000U;
    union {
        TbEkfSt1_t s1; TbEkfSt2_t s2; TbEkfSt3_t s3; TbEkfSt4_t s4;
        TbEkfSig1_t g1; TbEkfSig2_t g2; TbEkfOut_t o; TbEkfCfg_t c;
    } b;
    memset(&b, 0, sizeof(b));

    if (e->def->id == TB_GRP_EKF_CFG)
    {
        b.c.t01 = tb_now01();
        b.c.state = st->state;
        b.c.flags = st->flags;
        b.c.use_mask = (uint16_t)(st->use_mask | (st->nav_gps ? INS_NAV_TLM_GPS : 0U) |
                                  (st->nav_fallback ? INS_NAV_TLM_FALLBACK : 0U));
        b.c.run_id = st->run_id;
        b.c.t_align0 = (uint16_t)st->t_align0;
        b.c.t_align1 = (uint16_t)st->t_align1;
        b.c.align_n = tb_u16(st->align_n);
        b.c.cfg_crc = InsApp_CfgCrc();
        b.c.imu_ovf = tb_u16(h->imu_overflow);
        b.c.q_ovf = tb_u16(h->q_overflow);
        b.c.innov_lost = g_innov_lost;
        b.c.n_nan = (st->n_nan > 255U) ? 255U : (uint8_t)st->n_nan;
        return tb_put(p, e, &b);
    }
    if (e->def->id == TB_GRP_EKF_CKPT)
    {
        TbEkfCkpt_t ck;
        uint8_t id, idx;
        uint16_t t01;
        if (InsApp_CkptChunk(&id, &idx, &t01, ck.data) == 0U)
            return 1U;
        ck.t01 = t01;
        ck.ck_id = id;
        ck.ck_idx = idx;
        if (tb_put(p, e, &ck) == 0U)
            return 0U;
        InsApp_CkptAck();
        return 1U;
    }
    if (st->state != INS_ST_RUN || InsApp_Busy())
        return 1U;

    float sig[INS_N];
    switch (e->def->id)
    {
    case TB_GRP_EKF_ST1:
        b.s1.t01 = t;
        memcpy(b.s1.p, k->x.p, sizeof(b.s1.p));
        memcpy(b.s1.v, k->x.v, sizeof(b.s1.v));
        b.s1.flags = (uint8_t)((h->stat.stationary ? 0x01U : 0U) | (k->has_gnd ? 0x02U : 0U) |
                               (h->has_origin ? 0x04U : 0U) | (h->has_p0 ? 0x08U : 0U));
        break;
    case TB_GRP_EKF_ST2:
        b.s2.t01 = t;
        memcpy(b.s2.q, k->x.q, sizeof(b.s2.q));
        b.s2.b_baro = k->x.bbaro;
        b.s2.n_reset = tb_u16(k->n_reset);
        break;
    case TB_GRP_EKF_ST3:
        b.s3.t01 = t;
        memcpy(b.s3.bg, k->x.bg, sizeof(b.s3.bg));
        memcpy(b.s3.ba, k->x.ba, sizeof(b.s3.ba));
        break;
    case TB_GRP_EKF_ST4:
        b.s4.t01 = t;
        memcpy(b.s4.bgps, k->x.bgps, sizeof(b.s4.bgps));
        b.s4.p_d_gnd = k->p_d_gnd;
        b.s4.cpu_us = tb_u16(st->cpu_last_cyc / cyc_us);
        b.s4.cpu_max_us = tb_u16(st->cpu_max_cyc / cyc_us);
        break;
    case TB_GRP_EKF_SIG1:
        InsEkf_Sigma(k, sig);
        b.g1.t01 = t;
        for (int i = 0; i < 6; i++)
            b.g1.sig[i] = tb_u16f(sig[i], 1000.0f);
        for (int i = 6; i < 9; i++)
            b.g1.sig[i] = tb_u16f(sig[i], 1e4f);
        break;
    case TB_GRP_EKF_SIG2:
        InsEkf_Sigma(k, sig);
        b.g2.t01 = t;
        for (int i = 0; i < 3; i++)
        {
            b.g2.sig[i] = tb_u16f(sig[INS_IBG + i], 1e6f);
            b.g2.sig[3 + i] = tb_u16f(sig[INS_IBA + i], 1e4f);
            b.g2.sig[6 + i] = tb_u16f(sig[INS_IBGPS + i], 1000.0f);
        }
        b.g2.sig[9] = tb_u16f(sig[INS_IBBARO], 1000.0f);
        break;
    case TB_GRP_EKF_OUT:
    {
        InsNom_t o;
        uint32_t to;
        float r, pt, y;
        InsHz_Output(h, &o, &to);
        ins_q_to_euler(o.q, &r, &pt, &y);
        b.o.t01 = (uint16_t)to;
        memcpy(b.o.p, o.p, sizeof(b.o.p));
        for (int i = 0; i < 3; i++)
            b.o.v[i] = tb_i16(o.v[i], 1000.0f);
        b.o.euler[0] = tb_i16(r, 1e4f);
        b.o.euler[1] = tb_i16(pt, 1e4f);
        b.o.euler[2] = tb_i16(y, 1e4f);
        break;
    }
    default:
        return 1U;
    }
    return tb_put(p, e, &b);
}

static uint8_t tb_put_periodic(TbPacker_t *p, const TbEntry_t *e)
{
    if ((e->def->id >= TB_GRP_EKF_ST1) && (e->def->id <= TB_GRP_EKF_CKPT))
        return tb_put_ekf(p, e);
    if (e->def->id == TB_GRP_STAT)
    {
        TbStat_t s;
        s.t01 = tb_now01();
        s.profile = g_profile;
        s.n_groups = g_n_entries;
        s.cfg_count = g_cfg_count;
        s.imu_queue_max = g_imu_queue_max;
        s.imu_dropped = g_imu_dropped;
        s.sample_overwritten = g_sample_overwritten;
        s.record_deferred = g_record_deferred;
        s.frames_built = g_frames_built;
        s.cfg_crc = g_cfg_crc;
        s.filter_bypass = Prefilter_GetBypass();
        s.imu_gap = tb_u16(Scheduler_GetImuGapCount());
        s.tv_def_crc = TelemVars_DefCrc();
        s.tv_cfg_crc = TelemVars_CfgCrc();
        s.tv_deferred = TelemVars_Deferred();
        s.tv_n_vars = (uint8_t)TelemVars_Count();
        return tb_put(p, e, &s);
    }
    return 1U;
}

void TelemBlocks_Pack(TbContainer_t out[TB_CONTAINERS], uint16_t seq, const ControlSystem_t *sys)
{
    TbPacker_t p = { .c = out, .used = { 0U, 0U } };
    for (uint8_t k = 0U; k < TB_CONTAINERS; k++)
    {
        memset(&out[k], 0, sizeof(TbContainer_t));
        out[k].id = TB_CONTAINER_ID;
        out[k].seq_lo = (uint8_t)(seq & 0xFFU);
    }
    g_frames_built++;
    if (sys == NULL)
        return;

    for (uint8_t i = 0U; i < g_n_entries; i++)
    {
        TbEntry_t *e = &g_entries[i];
        if (e->def->id == TB_GRP_IMU)
        {
            while (g_imu_count > 0U)
            {
                if (tb_put(&p, e, &g_imu_q[g_imu_head]) == 0U)
                    break;
                g_imu_head = (uint8_t)((g_imu_head + 1U) % TB_IMU_QUEUE);
                g_imu_count--;
            }
        }
        else if (e->def->id == TB_GRP_EKF_INNOV)
        {
            while (g_innov_count > 0U)
            {
                if (tb_put(&p, e, &g_innov_q[g_innov_head]) == 0U)
                    break;
                g_innov_head = (uint8_t)((g_innov_head + 1U) % TB_INNOV_QUEUE);
                g_innov_count--;
            }
        }
        else if (e->def->kind == TB_KIND_SENSOR)
        {
            const void *src = tb_sensor_src(e->def->id);
            if ((e->pending != 0U) && (src != NULL) && (tb_put(&p, e, src) != 0U))
                e->pending = 0U;
        }
        else
        {
            const uint8_t n = (e->rate == 0U) ? 1U : e->rate;
            e->counter++;
            if (e->counter >= n)
            {
                e->counter = 0U;
                e->pending = 1U;
            }
            if ((e->pending != 0U) && (tb_put_periodic(&p, e) != 0U))
                e->pending = 0U;
        }
    }

    uint8_t *data[TB_CONTAINERS];
    for (uint8_t k = 0U; k < TB_CONTAINERS; k++)
        data[k] = out[k].data;
    TelemVars_Pack(data, p.used, TB_CONTAINERS, TB_PAYLOAD_BYTES, TelemBlocks_Tick01());
}
