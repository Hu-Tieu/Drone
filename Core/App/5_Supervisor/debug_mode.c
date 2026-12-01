/* ============================================================
 *        debug_mode.c - PC dieu khien motor truc tiep
 * ============================================================ */
#include "5_Supervisor/debug_mode.h"

typedef struct {
    float    target[4];
    float    applied[4];
    uint32_t last_cmd_ms;
    uint8_t  have_cmd;
    uint8_t  flags;
    uint8_t  cmd_count;
    uint16_t mag_seq;
} DebugMode_t;

static DebugMode_t dbg = {0};

static float clamp_duty(float d, uint8_t *clipped)
{
    if (!(d > 0.0f))
        return 0.0f;
    if (d > DEBUG_DUTY_MAX)
    {
        *clipped = 1U;
        return DEBUG_DUTY_MAX;
    }
    return d;
}

/* ============================================================
 *                         COMMAND
 * ============================================================ */
uint8_t DebugMode_Command(const float duty[4], uint32_t now_ms)
{
    if (duty == 0)
        return 0U;
    uint8_t clipped = 0U;
    for (uint8_t i = 0U; i < 4U; i++)
        dbg.target[i] = clamp_duty(duty[i], &clipped);
    dbg.flags = (uint8_t)((dbg.flags & (uint8_t)~DEBUG_FLAG_CLIPPED) |
                          ((clipped != 0U) ? DEBUG_FLAG_CLIPPED : 0U));
    dbg.last_cmd_ms = now_ms;
    dbg.have_cmd = 1U;
    dbg.cmd_count++;
    return 1U;
}

void DebugMode_Stop(void)
{
    for (uint8_t i = 0U; i < 4U; i++)
    {
        dbg.target[i] = 0.0f;
        dbg.applied[i] = 0.0f;
    }
    dbg.have_cmd = 0U;
    dbg.flags = 0U;
}

/* ============================================================
 *                           RUN
 * ============================================================ */
void DebugMode_Run(MotorCommand_t *u_esc, float dt, uint32_t now_ms, uint8_t vbat_low)
{
    const uint8_t hb_ok = (uint8_t)((dbg.have_cmd != 0U) &&
                                    ((now_ms - dbg.last_cmd_ms) <= DEBUG_HEARTBEAT_MS));
    uint8_t slewing = 0U;
    uint8_t spinning = 0U;

    if ((hb_ok == 0U) || (vbat_low != 0U))
    {
        for (uint8_t i = 0U; i < 4U; i++)
        {
            dbg.target[i] = 0.0f;
            dbg.applied[i] = 0.0f;
        }
        dbg.have_cmd = 0U;
    }
    else
    {
        const float step = DEBUG_SLEW_PER_S * ((dt > 0.0f) ? dt : 0.0f);
        for (uint8_t i = 0U; i < 4U; i++)
        {
            const float t = dbg.target[i];
            if (t <= dbg.applied[i])
            {
                dbg.applied[i] = t;
            }
            else if ((t - dbg.applied[i]) > step)
            {
                dbg.applied[i] += step;
                slewing = 1U;
            }
            else
            {
                dbg.applied[i] = t;
            }
            if (dbg.applied[i] > 0.0f)
                spinning = 1U;
        }
    }

    dbg.flags = (uint8_t)((dbg.flags & DEBUG_FLAG_CLIPPED) |
                          ((hb_ok != 0U) ? DEBUG_FLAG_HB_OK : 0U) |
                          ((slewing != 0U) ? DEBUG_FLAG_SLEWING : 0U) |
                          ((vbat_low != 0U) ? DEBUG_FLAG_VBAT_CUT : 0U) |
                          ((spinning != 0U) ? DEBUG_FLAG_SPINNING : 0U));

    u_esc->fl = dbg.applied[0];
    u_esc->fr = dbg.applied[1];
    u_esc->bl = dbg.applied[2];
    u_esc->br = dbg.applied[3];
}

/* ============================================================
 *                         STATUS
 * ============================================================ */
void DebugMode_MagSample(void)
{
    dbg.mag_seq++;
}

uint16_t DebugMode_MagSeq(void)
{
    return dbg.mag_seq;
}

float DebugMode_Applied(uint8_t i)
{
    return (i < 4U) ? dbg.applied[i] : 0.0f;
}

float DebugMode_Target(uint8_t i)
{
    return (i < 4U) ? dbg.target[i] : 0.0f;
}

uint8_t DebugMode_Flags(void)
{
    return dbg.flags;
}

uint16_t DebugMode_HeartbeatAgeMs(uint32_t now_ms)
{
    if (dbg.have_cmd == 0U)
        return 0xFFFFU;
    const uint32_t age = now_ms - dbg.last_cmd_ms;
    return (uint16_t)((age > 0xFFFEU) ? 0xFFFEU : age);
}

uint8_t DebugMode_CommandCount(void)
{
    return dbg.cmd_count;
}
