/*
 * dust.h - Sharp GP2Y1010AU0F optical dust sensor driver.
 *
 * Wiring: Vo -> 10k/10k divider -> P001 (ADC0 channel 1); the sensor's
 * infrared LED is switched by a 2N2222 driven from P008 (D7).
 */
#ifndef DUST_H
#define DUST_H
#include <stdint.h>

/* Readings averaged at power-on to form the clean-air baseline.
   The board must be started in clean air. */
#define DUST_BASELINE_N  15

/* Last averaged raw ADC value (0..4095), for the debugger. */
extern volatile uint16_t g_dust_raw;

void     dust_init(void);       /* P008 as output, LED off */
uint32_t dust_read_mv(void);    /* sensor Vo in mV, 10 pulses averaged, divider undone */

#endif
