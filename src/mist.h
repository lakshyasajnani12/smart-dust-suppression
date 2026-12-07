/*
 * mist.h - mist control: decides when the ultrasonic mist maker on P105
 * sprays, from the dust level, the gas alarm and the humidity.
 */
#ifndef MIST_H
#define MIST_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Values to watch in the e2 studio Expressions view */
extern volatile int     g_mist_on;      /* 1 = P105 HIGH, mist running         */
extern volatile int     g_mist_phase;   /* 0 idle, 1 spraying, 2 lockout       */
extern volatile int32_t g_mist_avg;     /* moving average of the dust reading  */
extern volatile int     g_mist_level;   /* mist rate 1..3 while spraying       */

void mist_init(void);   /* call once after dust_init(): P105 output, mist off */

/* Call once per loop, after the dust and gas readings.
   dust_ready = true once the dust baseline has been taken. */
void mist_update(int32_t dust_ugm3, bool dust_ready, bool gas_alarm, float rh_pct);

void mist_status(char *buf, size_t len);   /* one OLED line, e.g. "Mist: L2 ON 14s" */
void mist_set(bool on);                    /* switch the mist directly (also for testing) */

#endif
