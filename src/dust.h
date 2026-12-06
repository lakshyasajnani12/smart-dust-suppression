#ifndef DUST_H
#define DUST_H
#include <stdint.h>

#define DUST_BASELINE_N  15

extern volatile uint16_t g_dust_raw;

void     dust_init(void);
uint32_t dust_read_mv(void);

#endif
