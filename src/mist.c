#include "common_data.h"
#include "app_pins.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include "mist.h"

#define DUST_ON_UG       50
#define DUST_OFF_UG      25
#define LEVEL2_UG        100
#define LEVEL3_UG        200
#define RH_SKIP_PCT      80.0f
#define DUST_AVG_N       5
#define SPRAY_MS         20000
#define LOCKOUT_MS       60000
#define LOCKOUT_HIGH_MS  30000
#define SETTLE_MS        30000   /* ignore dust after a burst (sensor sees mist) */

enum { MIST_IDLE = 0, MIST_SPRAY = 1, MIST_LOCKOUT = 2 };

volatile int     g_mist_on    = 0;
volatile int     g_mist_phase = MIST_IDLE;
volatile int32_t g_mist_avg   = 0;
volatile int     g_mist_level = 0;

static int32_t  buf_[DUST_AVG_N];
static int      n_     = 0;
static int      i_     = 0;
static bool     dusty_ = false;
static bool     ready_ = false;
static bool     gas_   = false;
static float    rh_    = 0.0f;
static uint32_t t0_    = 0;
static uint32_t k_     = 0;

static uint32_t now_ms(void)
{
    return (uint32_t) (xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void mist_set(bool on)
{
    g_mist_on = on ? 1 : 0;
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_MIST, on ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

void mist_init(void)
{
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_MIST,
                    IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    mist_set(false);
    g_mist_phase = MIST_IDLE;
    n_ = 0;
    i_ = 0;
    dusty_ = false;
}

void mist_update(int32_t dust_ugm3, bool dust_ready, bool gas_alarm, float rh_pct)
{
    uint32_t t        = now_ms() - t0_;
    bool     settling = (g_mist_phase == MIST_SPRAY) ||
                        (g_mist_phase == MIST_LOCKOUT && t < SETTLE_MS);

    ready_ = dust_ready;
    gas_   = gas_alarm;
    rh_    = rh_pct;

    if (!dust_ready || settling)
    {
        n_ = 0;
        i_ = 0;
    }
    else
    {
        buf_[i_] = dust_ugm3;
        i_ = (i_ + 1) % DUST_AVG_N;
        if (n_ < DUST_AVG_N) { n_++; }

        int32_t sum = 0;
        for (int k = 0; k < n_; k++) { sum += buf_[k]; }
        g_mist_avg = sum / n_;
    }

    bool avg_ok = (n_ == DUST_AVG_N);
    if (avg_ok)
    {
        if (g_mist_avg > DUST_ON_UG)  { dusty_ = true; }
        if (g_mist_avg < DUST_OFF_UG) { dusty_ = false; }
    }

    switch (g_mist_phase)
    {
        case MIST_IDLE:
            if (avg_ok && dusty_ && !gas_alarm && rh_pct < RH_SKIP_PCT)
            {
                g_mist_level = (g_mist_avg > LEVEL3_UG) ? 3 :
                               (g_mist_avg > LEVEL2_UG) ? 2 : 1;
                k_ = 0;
                mist_set(true);
                g_mist_phase = MIST_SPRAY;
                t0_ = now_ms();
            }
            break;

        case MIST_SPRAY:
            if (gas_alarm || t >= SPRAY_MS)
            {
                mist_set(false);
                g_mist_phase = MIST_LOCKOUT;
                t0_ = now_ms();
            }
            else
            {
                /* level 1: 1/2 on, level 2: 2/3 on, level 3: always on */
                k_++;
                bool on = (g_mist_level == 3) ? true :
                          (g_mist_level == 2) ? ((k_ % 3U) != 2U) :
                                                ((k_ % 2U) == 0U);
                if (on != (g_mist_on != 0)) { mist_set(on); }
            }
            break;

        default:
            if (t >= ((g_mist_level == 3) ? LOCKOUT_HIGH_MS : LOCKOUT_MS))
            {
                g_mist_phase = MIST_IDLE;
                g_mist_level = 0;
            }
            break;
    }
}

void mist_status(char *buf, size_t len)
{
    uint32_t t = now_ms() - t0_;

    if (g_mist_phase == MIST_SPRAY)
    {
        snprintf(buf, len, "Mist: L%d ON %lus", g_mist_level,
                 (unsigned long) ((SPRAY_MS - t) / 1000U));
    }
    else if (g_mist_phase == MIST_LOCKOUT)
    {
        uint32_t lock = (g_mist_level == 3) ? LOCKOUT_HIGH_MS : LOCKOUT_MS;
        snprintf(buf, len, "Mist: wait %lus", (unsigned long) ((lock - t) / 1000U));
    }
    else if (!ready_)              { snprintf(buf, len, "Mist: calibrating"); }
    else if (gas_)                 { snprintf(buf, len, "Mist: off (gas)"); }
    else if (rh_ >= RH_SKIP_PCT)   { snprintf(buf, len, "Mist: off (humid)"); }
    else if (n_ < DUST_AVG_N)      { snprintf(buf, len, "Mist: averaging"); }
    else                           { snprintf(buf, len, "Mist: off avg>%d", DUST_ON_UG); }
}
