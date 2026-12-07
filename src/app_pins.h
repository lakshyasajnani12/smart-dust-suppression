/*
 * app_pins.h - pin assignments for the RA6E2 (R7FA6E2BB3CFM) on the
 * QuickConnect Beginner's Kit (QC-BEKITPOC2Z).
 *
 * Every RA6E2 signal pin is 3.3 V only:
 *   - the 5 V analog sensor outputs reach the ADC through 10k/10k dividers;
 *   - the 5 V loads (dust-sensor LED, buzzer, mist module) are switched by
 *     2N2222 NPN transistors on their ground side (low-side switches).
 *
 * Pins configured in the FSP configurator, not here:
 *   P100 SCL / P101 SDA  IIC channel 0 (r_iic_b_master), set on the I3C rows
 *                        of the Pins tab. SCI0 is disabled, because by
 *                        default it claims P100/P101.
 *   P000 (AN000)         ADC0 channel 0: MQ-135 gas sensor (A0 header)
 *   P001 (AN001)         ADC0 channel 1: GP2Y1010 dust sensor Vo (A1 header)
 *
 * Pins kept free on purpose: P108/P300 (SWD debugger), P200/P201 (NMI, boot
 * mode) and P212/P213 (crystal).
 */
#ifndef APP_PINS_H
#define APP_PINS_H
#include "bsp_api.h"

/* On-board LEDs (active HIGH): LED1 blinks once per loop, LED2 is lit
   during start-up and goes off when every driver has opened. */
#define PIN_LED1        BSP_IO_PORT_01_PIN_04   /* P104 */
#define PIN_LED2        BSP_IO_PORT_01_PIN_12   /* P112 */

/* The board's 2.2 kOhm I2C pull-up resistors on SCL/SDA are powered from
   these two pins, not from 3.3 V. They must be driven HIGH before any I2C
   transfer, or the bus has no pull-ups and the sensors never answer. */
#define PIN_I2C_PU_SCL  BSP_IO_PORT_04_PIN_00   /* P400 -> SCL pull-up */
#define PIN_I2C_PU_SDA  BSP_IO_PORT_04_PIN_01   /* P401 -> SDA pull-up */

/* Outputs. All three are set as outputs with initial level LOW, so the mist,
   buzzer and dust LED stay off while the board resets and boots. */
#define PIN_MIST        BSP_IO_PORT_01_PIN_05   /* D2 P105 -> 300 Ohm -> 2N2222 base; HIGH = mist on   */
#define PIN_BUZZER      BSP_IO_PORT_04_PIN_08   /* D3 P408 -> 1 kOhm  -> 2N2222 base; HIGH = beep      */
#define PIN_DUST_LED    BSP_IO_PORT_00_PIN_08   /* D7 P008 -> 1 kOhm  -> 2N2222 base; HIGH = IR LED on */

#endif
