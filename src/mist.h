#ifndef MIST_H
#define MIST_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

extern volatile int     g_mist_on;
extern volatile int     g_mist_phase;   /* 0 idle, 1 spray, 2 lockout */
extern volatile int32_t g_mist_avg;
extern volatile int     g_mist_level;   /* 1..3 while spraying */

void mist_init(void);
void mist_update(int32_t dust_ugm3, bool dust_ready, bool gas_alarm, float rh_pct);
void mist_status(char *buf, size_t len);
void mist_set(bool on);

#endif
