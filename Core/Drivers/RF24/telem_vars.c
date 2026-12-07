#include "telem_vars.h"
#include "telem_blocks.h"
#include "rf24.h"
#include "main.h"
#include "flight_system.h"
#include "5_Supervisor/flight_mode.h"
#include "5_Supervisor/arm_check.h"
#include "5_Supervisor/health.h"
#include "5_Supervisor/fault_report.h"
#include "5_Supervisor/rc_failsafe.h"
#include "1_Estimation/ins_ekf/ins_app.h"
#include "3_Control/position_hold.h"
#include "Receiver/receiver.h"
#include "IMU/imu.h"
#include "PWM/PWM.h"
#include "GPS/gps.h"
#include "TOF/tof.h"
#include <string.h>

extern ControlSystem_t sys;

/* ============================================================
 *                      SOURCE HELPERS
 * ============================================================ */
static uint8_t tv_ekf_nav(void)
{
    const InsAppStatus_t *st = InsApp_Status();
    return (uint8_t)((st->nav_gps ? 0x01U : 0U) | (st->nav_fallback ? 0x02U : 0U));
}

static uint8_t tv_rc_sw(void)
{
    const RcSwitches_t *sw = Receiver_Switches();
    return (uint8_t)((sw->swa & 1U) | ((sw->swb & 1U) << 1) | ((sw->swc & 3U) << 2) | ((sw->swd & 1U) << 4));
}

static uint8_t tv_alt_source(void)
{
    return (sys.alt_src.src == ALT_SRC_INS) ? (uint8_t)TELEM_ALT_SOURCE_INS : (uint8_t)sys.alt_est.source;
}

static uint8_t tv_fil_ins(void)
{
    return (uint8_t)((sys.att_src.src == ATT_SRC_INS) && (InsApp_Status()->state == INS_ST_RUN));
}

static float tv_fil_rate(uint8_t i)
{
    const float imu[3] = { sys.sensor.imu.gx, sys.sensor.imu.gy, sys.sensor.imu.gz };
    const float cf[3] = { sys.state.omega_body.x, sys.state.omega_body.y, sys.state.omega_body.z };
    return (tv_fil_ins() != 0U) ? (imu[i] - InsApp_Horizon()->ekf.x.bg[i]) : cf[i];
}

static float tv_fil_acc(uint8_t i)
{
    const float imu[3] = { sys.sensor.imu.ax, sys.sensor.imu.ay, sys.sensor.imu.az };
    const float cf[3] = { sys.state.accel_body.x, sys.state.accel_body.y, sys.state.accel_body.z };
    return (tv_fil_ins() != 0U) ? (imu[i] + InsApp_Horizon()->ekf.x.ba[i]) : cf[i];
}

static float tv_ekf_align_s(void)
{
    const InsAppStatus_t *st = InsApp_Status();
    if ((st->state != INS_ST_ALIGN) || (st->align_n == 0U))
        return 0.0f;
    return (float)(TelemBlocks_Tick01() - st->t_align0) * 1.0e-4f;
}

static uint8_t tv_gps_cfg_status(void)
{
    const GPS_CfgStatus_t st = GPS_GetConfigStatus();
    return (uint8_t)(((uint8_t)st & TELEM_GPS_CFG_STATUS_MASK) |
                     ((GpsNav_GetConfig()->from_pc != 0U) ? TELEM_GPS_CFG_NAV_FROM_PC : 0U) |
                     ((st != GPS_CFG_IDLE) ? TELEM_GPS_CFG_RX_FROM_PC : 0U));
}

typedef struct {
    SchedulerDiag_t d;
    uint8_t imu_max_depth;
    uint32_t t_ms;
    uint8_t valid;
} TvDiag_t;

static const TvDiag_t *tv_diag(void)
{
    static TvDiag_t c;
    const uint32_t now = HAL_GetTick();
    if ((c.valid == 0U) || ((now - c.t_ms) >= 200U))
    {
        Diag_Snapshot(&c.d);
        c.imu_max_depth = (uint8_t)((imu_queue_stats.max_depth > 255U) ? 255U : imu_queue_stats.max_depth);
        imu_queue_stats.max_depth = 0U;
        c.t_ms = now;
        c.valid = 1U;
    }
    return &c;
}

/* ============================================================
 *                        ENCODERS
 * ============================================================ */
static float tv_round(float v, float lo, float hi)
{
    if (!(v == v))
        return 0.0f;
    v = (v >= 0.0f) ? (v + 0.5f) : (v - 0.5f);
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return v;
}

static void put_f32(uint8_t *d, float v)
{
    memcpy(d, &v, 4U);
}

static void put_i16(uint8_t *d, float v)
{
    const int16_t x = (int16_t)tv_round(v, -32768.0f, 32767.0f);
    memcpy(d, &x, 2U);
}

static void put_u16(uint8_t *d, float v)
{
    const uint16_t x = (uint16_t)tv_round(v, 0.0f, 65535.0f);
    memcpy(d, &x, 2U);
}

static void put_u8(uint8_t *d, float v)
{
    d[0] = (uint8_t)tv_round(v, 0.0f, 255.0f);
}

static void put_u32(uint8_t *d, uint32_t v)
{
    memcpy(d, &v, 4U);
}

#define TV_PUT_F32(d, e, s) put_f32((d), (float)(e) * (float)(s))
#define TV_PUT_I16(d, e, s) put_i16((d), (float)(e) * (float)(s))
#define TV_PUT_U16(d, e, s) put_u16((d), (float)(e) * (float)(s))
#define TV_PUT_U8(d, e, s)  put_u8((d), (float)(e) * (float)(s))
#define TV_PUT_U32(d, e, s) put_u32((d), (uint32_t)(e) * (uint32_t)(s))

#define TV_SIZE_F32 4U
#define TV_SIZE_I16 2U
#define TV_SIZE_U16 2U
#define TV_SIZE_U8  1U
#define TV_SIZE_U32 4U

/* ============================================================
 *                     TABLE FROM .def
 * ============================================================ */
#define TV(name, expr, type, scale) static void tvg_##name(uint8_t *d) { TV_PUT_##type(d, expr, scale); }
#include "telem_vars.def"
#undef TV

typedef struct {
    void (*get)(uint8_t *d);
    uint8_t size;
} TvVar_t;

#define TV(name, expr, type, scale) { tvg_##name, TV_SIZE_##type },
static const TvVar_t TV_VARS[] = {
#include "telem_vars.def"
};
#undef TV

#define TV_N ((uint16_t)(sizeof(TV_VARS) / sizeof(TV_VARS[0])))

#define TV(name, expr, type, scale) #name "," #type "," #scale "\n"
static const char TV_DEF_TEXT[] =
#include "telem_vars.def"
;
#undef TV

/* ============================================================
 *                 DEFAULT PLAN FROM telem_sets.def
 * ============================================================ */
#define TV(name, expr, type, scale) #name,
static const char *const TV_NAMES[] = {
#include "telem_vars.def"
};
#undef TV

typedef struct {
    uint8_t k;
    uint8_t flags;
    uint16_t hz;
    const char *names;
} TvDefaultSet_t;

typedef struct {
    uint8_t group;
    uint8_t rate;
} TvDefaultRaw_t;

#define T01  TV_SET_FLAG_T01
#define CHG  TV_SET_FLAG_ON_CHANGE

#define TRAW(g, rate)
#define TSET(k, hz, fl, ...) { (k), (uint8_t)(fl), (hz), #__VA_ARGS__ },
static const TvDefaultSet_t TV_DEFAULT_SETS[] = {
#include "telem_sets.def"
};
#undef TSET
#undef TRAW

#define TSET(k, hz, fl, ...)
#define TRAW(g, rate) { TB_GRP_##g, (rate) },
static const TvDefaultRaw_t TV_DEFAULT_RAW[] = {
#include "telem_sets.def"
};
#undef TSET
#undef TRAW
#undef T01
#undef CHG

#define TV_N_DEFAULT_SETS ((uint8_t)(sizeof(TV_DEFAULT_SETS) / sizeof(TV_DEFAULT_SETS[0])))
#define TV_N_DEFAULT_RAW  ((uint8_t)(sizeof(TV_DEFAULT_RAW) / sizeof(TV_DEFAULT_RAW[0])))

/* ============================================================
 *                          STATE
 * ============================================================ */
typedef struct {
    uint8_t  n;
    uint8_t  flags;
    uint16_t period01;
    uint8_t  ids[TV_SET_MAX_VARS];
} TvSetCfg_t;

typedef struct {
    TvSetCfg_t c;
    uint8_t  size;
    uint8_t  started;
    uint8_t  has_last;
    uint32_t next_due;
    uint8_t  last[TV_REC_MAX];
} TvSet_t;

static TvSetCfg_t g_stage[TV_MAX_SETS];
static TvSet_t g_sets[TV_MAX_SETS];
static uint8_t g_n_sets = 0U;
static uint16_t g_def_crc = 0U;
static uint8_t g_def_crc_ok = 0U;
static uint16_t g_cfg_crc = 0U;
static uint16_t g_deferred = 0U;

/* ============================================================
 *                           CRC
 * ============================================================ */
static uint16_t crc16_ccitt(uint16_t crc, const uint8_t *b, uint32_t n)
{
    for (uint32_t i = 0U; i < n; i++)
    {
        crc ^= (uint16_t)((uint16_t)b[i] << 8);
        for (uint8_t k = 0U; k < 8U; k++)
            crc = (uint16_t)((crc & 0x8000U) ? ((crc << 1) ^ 0x1021U) : (crc << 1));
    }
    return crc;
}

void TelemVars_Init(void)
{
    g_def_crc = crc16_ccitt(0xFFFFU, (const uint8_t *)TV_DEF_TEXT, sizeof(TV_DEF_TEXT) - 1U);
    g_def_crc_ok = 1U;
}

uint16_t TelemVars_Count(void)
{
    return TV_N;
}

uint16_t TelemVars_DefCrc(void)
{
    if (g_def_crc_ok == 0U)
        TelemVars_Init();
    return g_def_crc;
}

uint16_t TelemVars_CfgCrc(void)
{
    return g_cfg_crc;
}

uint16_t TelemVars_Deferred(void)
{
    return g_deferred;
}

uint8_t TelemVars_NumSets(void)
{
    return g_n_sets;
}

/* ============================================================
 *                         COMMAND
 * ============================================================ */
static uint8_t set_size(const TvSetCfg_t *c)
{
    uint16_t s = (uint16_t)(1U + ((c->flags & TV_SET_FLAG_T01) ? 2U : 0U));
    for (uint8_t i = 0U; i < c->n; i++)
        s = (uint16_t)(s + TV_VARS[c->ids[i]].size);
    return (s > 255U) ? 255U : (uint8_t)s;
}

static uint8_t add_ids(TvSetCfg_t *c, const int16_t *ids, uint8_t n)
{
    if ((uint16_t)c->n + n > TV_SET_MAX_VARS)
        return 0U;
    for (uint8_t i = 0U; i < n; i++)
    {
        if ((ids[i] < 0) || ((uint16_t)ids[i] >= TV_N))
            return 0U;
        c->ids[c->n++] = (uint8_t)ids[i];
    }
    return 1U;
}

static uint8_t commit(void)
{
    uint8_t sizes[TV_MAX_SETS];
    uint16_t crc = 0xFFFFU;
    uint8_t n_sets = 0U;
    for (uint8_t k = 0U; k < TV_MAX_SETS; k++)
    {
        const TvSetCfg_t *c = &g_stage[k];
        sizes[k] = 0U;
        if (c->n == 0U)
            continue;
        sizes[k] = set_size(c);
        if (sizes[k] > TV_REC_MAX)
            return 0U;
        const uint8_t h[4] = { k, c->flags, (uint8_t)(c->period01 & 0xFFU), (uint8_t)(c->period01 >> 8) };
        crc = crc16_ccitt(crc, h, 4U);
        crc = crc16_ccitt(crc, c->ids, c->n);
        n_sets++;
    }

    __disable_irq();
    for (uint8_t k = 0U; k < TV_MAX_SETS; k++)
    {
        memset(&g_sets[k], 0, sizeof(TvSet_t));
        g_sets[k].c = g_stage[k];
        g_sets[k].size = sizes[k];
    }
    g_n_sets = n_sets;
    g_cfg_crc = (n_sets != 0U) ? crc : 0U;
    g_deferred = 0U;
    __enable_irq();
    return 1U;
}

static int16_t tv_find(const char *s, uint8_t len)
{
    for (uint16_t i = 0U; i < (uint16_t)(sizeof(TV_NAMES) / sizeof(TV_NAMES[0])); i++)
        if ((strncmp(TV_NAMES[i], s, len) == 0) && (TV_NAMES[i][len] == '\0'))
            return (int16_t)i;
    return -1;
}

static uint8_t tv_parse_names(const char *s, TvSetCfg_t *c)
{
    c->n = 0U;
    while (*s != '\0')
    {
        while ((*s == ',') || (*s == ' ') || (*s == '\t'))
            s++;
        const char *b = s;
        while ((*s != '\0') && (*s != ',') && (*s != ' ') && (*s != '\t'))
            s++;
        if (s == b)
            continue;
        const int16_t id = tv_find(b, (uint8_t)(s - b));
        if ((id < 0) || (c->n >= TV_SET_MAX_VARS))
            return 0U;
        c->ids[c->n++] = (uint8_t)id;
    }
    return (uint8_t)(c->n != 0U);
}

uint8_t TelemVars_ApplyDefaults(void)
{
    uint8_t ok = 1U;
    memset(g_stage, 0, sizeof(g_stage));
    for (uint8_t i = 0U; i < TV_N_DEFAULT_SETS; i++)
    {
        const TvDefaultSet_t *d = &TV_DEFAULT_SETS[i];
        TvSetCfg_t *c = &g_stage[d->k];
        c->flags = d->flags;
        c->period01 = (uint16_t)(10000U / d->hz);
        if ((tv_parse_names(d->names, c) == 0U) || (set_size(c) > TV_REC_MAX))
        {
            memset(c, 0, sizeof(*c));
            ok = 0U;
        }
    }
    if (commit() == 0U)
        ok = 0U;

    for (uint8_t i = 0U; i < TV_N_DEFAULT_RAW; i++)
    {
        const int16_t vals[3] = { (int16_t)(((uint16_t)TV_DEFAULT_RAW[i].group << 8) | TV_DEFAULT_RAW[i].rate),
                                  (int16_t)-1, (int16_t)-1 };
        const uint8_t flags = (uint8_t)(((i == 0U) ? TB_CFG_FLAG_CLEAR : 0U) |
                                        ((i == (uint8_t)(TV_N_DEFAULT_RAW - 1U)) ? TB_CFG_FLAG_COMMIT : 0U));
        if (TelemBlocks_ConfigChunk(TB_PROFILE_BLOCKS, flags, 1U, vals) == 0U)
            ok = 0U;
    }
    return ok;
}

uint8_t TelemVars_Command(const int16_t *v, uint8_t n_vals)
{
    if ((v == NULL) || (n_vals < 2U))
        return 0U;
    switch ((uint8_t)v[1])
    {
    case TV_OP_DEFAULT:
        return TelemVars_ApplyDefaults();
    case TV_OP_CLEAR:
        memset(g_stage, 0, sizeof(g_stage));
        return 1U;
    case TV_OP_SET:
    {
        if (n_vals < 6U)
            return 0U;
        const int16_t k = v[2], rate = v[3], n = v[5];
        if ((k < 0) || (k >= (int16_t)TV_MAX_SETS) || (rate < 1) || (rate > 1000) ||
            (n < 1) || (n > (int16_t)TV_SET_IDS_PER_CMD) || ((uint8_t)(6 + n) > n_vals))
            return 0U;
        TvSetCfg_t *c = &g_stage[k];
        memset(c, 0, sizeof(*c));
        c->flags = (uint8_t)(v[4] & (TV_SET_FLAG_T01 | TV_SET_FLAG_ON_CHANGE));
        c->period01 = (uint16_t)(10000 / rate);
        if (add_ids(c, &v[6], (uint8_t)n) == 0U)
        {
            c->n = 0U;
            return 0U;
        }
        return 1U;
    }
    case TV_OP_ADD:
    {
        if (n_vals < 4U)
            return 0U;
        const int16_t k = v[2], n = v[3];
        if ((k < 0) || (k >= (int16_t)TV_MAX_SETS) || (g_stage[k].n == 0U) ||
            (n < 1) || (n > (int16_t)TV_ADD_IDS_PER_CMD) || ((uint8_t)(4 + n) > n_vals))
            return 0U;
        return add_ids(&g_stage[k], &v[4], (uint8_t)n);
    }
    case TV_OP_COMMIT:
        return commit();
    default:
        return 0U;
    }
}

/* ============================================================
 *                         PACKING
 * ============================================================ */
static uint8_t build(const TvSet_t *s, uint8_t k, uint32_t now01, uint8_t *rec)
{
    uint8_t len = 0U;
    rec[len++] = (uint8_t)(TV_SET_ID_BASE | k);
    if (s->c.flags & TV_SET_FLAG_T01)
    {
        const uint16_t t = (uint16_t)now01;
        memcpy(&rec[len], &t, 2U);
        len = (uint8_t)(len + 2U);
    }
    for (uint8_t i = 0U; i < s->c.n; i++)
    {
        const TvVar_t *var = &TV_VARS[s->c.ids[i]];
        var->get(&rec[len]);
        len = (uint8_t)(len + var->size);
    }
    return len;
}

void TelemVars_Pack(uint8_t *const data[], uint8_t used[], uint8_t n_containers, uint8_t cap, uint32_t now01)
{
    if (g_n_sets == 0U)
        return;

    uint8_t order[TV_MAX_SETS];
    uint32_t key[TV_MAX_SETS];
    uint8_t n_due = 0U;
    static uint8_t recs[TV_MAX_SETS][TV_REC_MAX];
    uint8_t by_change[TV_MAX_SETS];

    for (uint8_t k = 0U; k < TV_MAX_SETS; k++)
    {
        TvSet_t *s = &g_sets[k];
        if (s->c.n == 0U)
            continue;
        if (s->started == 0U)
        {
            s->started = 1U;
            s->next_due = now01;
        }
        const uint8_t t_due = (uint8_t)((int32_t)(now01 - s->next_due) >= 0);
        uint8_t changed = 0U;
        if (((s->c.flags & TV_SET_FLAG_ON_CHANGE) != 0U) || (t_due != 0U))
        {
            (void)build(s, k, now01, recs[k]);
            if ((s->c.flags & TV_SET_FLAG_ON_CHANGE) && (t_due == 0U))
            {
                const uint8_t off = (uint8_t)(1U + ((s->c.flags & TV_SET_FLAG_T01) ? 2U : 0U));
                changed = (uint8_t)((s->has_last == 0U) ||
                                    (memcmp(&recs[k][off], &s->last[off], (size_t)(s->size - off)) != 0));
            }
        }
        if ((t_due == 0U) && (changed == 0U))
            continue;
        const uint32_t kk = changed ? now01 : s->next_due;
        uint8_t j = n_due;
        while ((j > 0U) && ((int32_t)(key[j - 1U] - kk) > 0))
        {
            order[j] = order[j - 1U];
            key[j] = key[j - 1U];
            j--;
        }
        order[j] = k;
        key[j] = kk;
        by_change[k] = changed;
        n_due++;
    }

    for (uint8_t i = 0U; i < n_due; i++)
    {
        const uint8_t k = order[i];
        TvSet_t *s = &g_sets[k];
        uint8_t placed = 0U;
        for (uint8_t c = 0U; c < n_containers; c++)
        {
            if ((uint16_t)used[c] + s->size <= cap)
            {
                memcpy(&data[c][used[c]], recs[k], s->size);
                used[c] = (uint8_t)(used[c] + s->size);
                placed = 1U;
                break;
            }
        }
        if (placed == 0U)
        {
            if (g_deferred < 0xFFFFU)
                g_deferred++;
            continue;
        }
        memcpy(s->last, recs[k], s->size);
        s->has_last = 1U;
        s->next_due += s->c.period01;
        if ((by_change[k] != 0U) || ((int32_t)(now01 - s->next_due) >= 0))
            s->next_due = now01 + s->c.period01;
    }
}
