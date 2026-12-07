/*
 * mist.c - mist control for the USB ultrasonic mist maker.
 *
 * Hardware: P105 (D2) -> 300 Ohm -> 2N2222 base. The module's BAT+ pad is on
 * 5 V and its BAT- pad goes to the collector, so P105 HIGH = mist on.
 * Base current = (3.3 V - 0.7 V) / 300 Ohm = about 8.7 mA for a ~400 mA load.
 * The module's own USB-C port must stay unplugged (its ground would bypass
 * the transistor).
 *
 * Decision, once per loop (~1.2 s):
 *   - spray only when the dust average is high, there is no gas alarm and
 *     the humidity is below 80 %;
 *   - one 20 s burst, then a lockout (60 s, or 30 s after a level-3 burst);
 *   - a gas alarm (smoke) stops a burst at once and blocks new ones.
 *
 * Self-trigger protection: the optical dust sensor sees mist droplets as
 * dust. Dust readings taken during a burst and for SETTLE_MS after it are
 * thrown away, and the average is refilled from fresh readings.
 */
#include "common_data.h"
#include "app_pins.h"
#include "FreeRTOS.h"
#include "task.h"
#include <stdio.h>
#include "mist.h"

/* Thresholds on the dust reading (relative ug/m3). ON and OFF differ
   (hysteresis), so a value hovering near one level can't toggle the mist. */
#define DUST_ON_UG       50
#define DUST_OFF_UG      25
#define LEVEL2_UG        100      /* above this: level 2 (mist 2/3 of the time) */
#define LEVEL3_UG        200      /* above this: level 3 (mist all the time)    */
#define RH_SKIP_PCT      80.0f    /* no spray at or above this humidity         */
#define DUST_AVG_N       5        /* readings in the moving average (~6 s)      */

/* Timing (milliseconds, measured with the FreeRTOS tick) */
#define SPRAY_MS         20000    /* length of one burst                        */
#define LOCKOUT_MS       60000    /* wait after a burst                         */
#define LOCKOUT_HIGH_MS  30000    /* shorter wait after a level-3 burst         */
#define SETTLE_MS        30000    /* ignore dust readings this long after a burst */

enum { MIST_IDLE = 0, MIST_SPRAY = 1, MIST_LOCKOUT = 2 };

volatile int     g_mist_on    = 0;
volatile int     g_mist_phase = MIST_IDLE;
volatile int32_t g_mist_avg   = 0;
volatile int     g_mist_level = 0;

static int32_t  buf_[DUST_AVG_N];   /* ring buffer for the moving average   */
static int      n_     = 0;         /* readings in the buffer               */
static int      i_     = 0;         /* next slot to write                   */
static bool     dusty_ = false;     /* hysteresis state: air counted dusty  */
static bool     ready_ = false;     /* last dust_ready seen (for the OLED)  */
static bool     gas_   = false;     /* last gas_alarm seen (for the OLED)   */
static float    rh_    = 0.0f;      /* last humidity seen (for the OLED)    */
static uint32_t t0_    = 0;         /* time the current phase started       */
static uint32_t k_     = 0;         /* loop count inside a burst            */

/* Milliseconds since start-up, from the FreeRTOS tick counter. */
static uint32_t now_ms(void)
{
    return (uint32_t) (xTaskGetTickCount() * portTICK_PERIOD_MS);
}

void mist_set(bool on)
{
    g_mist_on = on ? 1 : 0;
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_MIST, on ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

/* GPIO set-up: P105 as an output, initial level LOW, so the mist can't
   start while the board boots. */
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
    uint32_t t        = now_ms() - t0_;   /* time spent in the current phase */
    bool     settling = (g_mist_phase == MIST_SPRAY) ||
                        (g_mist_phase == MIST_LOCKOUT && t < SETTLE_MS);

    ready_ = dust_ready;
    gas_   = gas_alarm;
    rh_    = rh_pct;

    /* Moving average of the dust reading. While the baseline is still being
       taken, or while mist is in the air, empty the buffer instead. */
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

    /* Decide "dusty" only from a full average (5 clean readings). */
    bool avg_ok = (n_ == DUST_AVG_N);
    if (avg_ok)
    {
        if (g_mist_avg > DUST_ON_UG)  { dusty_ = true; }
        if (g_mist_avg < DUST_OFF_UG) { dusty_ = false; }
    }

    switch (g_mist_phase)
    {
        case MIST_IDLE:
            /* Start a burst: dusty, no gas/smoke, air not already wet.
               The level (mist rate) is fixed at the start of the burst. */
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
            /* End the burst after SPRAY_MS, or at once on a gas alarm. */
            if (gas_alarm || t >= SPRAY_MS)
            {
                mist_set(false);
                g_mist_phase = MIST_LOCKOUT;
                t0_ = now_ms();
            }
            else
            {
                /* The module is on/off only, so the rate is set by on-time,
                   one step per loop: level 1 on every 2nd loop (1/2),
                   level 2 on 2 loops of 3 (2/3), level 3 always on. */
                k_++;
                bool on = (g_mist_level == 3) ? true :
                          (g_mist_level == 2) ? ((k_ % 3U) != 2U) :
                                                ((k_ % 2U) == 0U);
                if (on != (g_mist_on != 0)) { mist_set(on); }
            }
            break;

        default: /* MIST_LOCKOUT: wait before the next burst is allowed */
            if (t >= ((g_mist_level == 3) ? LOCKOUT_HIGH_MS : LOCKOUT_MS))
            {
                g_mist_phase = MIST_IDLE;
                g_mist_level = 0;
            }
            break;
    }
}

/* One OLED line that says what the mist is doing and why. */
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
