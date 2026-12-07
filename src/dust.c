/*
 * dust.c - Sharp GP2Y1010AU0F optical dust sensor.
 *
 * The sensor's infrared LED must be pulsed. Datasheet timing:
 *   LED on -> sample Vo 0.28 ms later -> LED off at 0.32 ms -> repeat every 10 ms.
 * Vo rises with the amount of light scattered by particles in the air.
 *
 * Hardware: P008 (D7) -> 1 kOhm -> 2N2222 base; the collector pulls the
 * sensor's LED pin to ground, so P008 HIGH = LED on. Vo -> 10k/10k divider
 * -> P001 (ADC0 channel 1), so the pin sees half the sensor voltage.
 */
#include <stdbool.h>
#include "dust.h"
#include "app_pins.h"
#include "common_data.h"
#include "new_thread0.h"

#define DUST_SAMPLES        10     /* pulses averaged per reading                 */
#define DUST_DIVIDER_X1000  2000   /* 10k + 10k divider: Vo = pin voltage x 2.000 */

volatile uint16_t g_dust_raw = 0;  /* last averaged raw ADC value, for the debugger */

/* Switch the sensor's IR LED (through the 2N2222). */
static void dust_led(bool on)
{
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_DUST_LED, on ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

/* GPIO set-up: P008 as a push-pull output, initial level LOW (LED off). */
void dust_init(void)
{
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_DUST_LED,
                    IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    dust_led(false);
}

/*
 * One 0.32 ms LED pulse with an ADC sample 0.28 ms after the LED turns on.
 *
 * Timing constraint: the whole pulse runs inside a FreeRTOS critical section
 * (interrupts masked), so no task switch or tick can stretch the 280 us
 * delay. The section lasts only ~0.33 ms, well under one 1 ms RTOS tick.
 * The ADC is in single-scan mode: scanStart converts channels 0 and 1 once,
 * and we poll the status (with a timeout) instead of using a callback.
 */
static uint16_t dust_one_sample(void)
{
    adc_status_t st;
    uint16_t raw = 0;

    taskENTER_CRITICAL();
    dust_led(true);
    R_BSP_SoftwareDelay(280, BSP_DELAY_UNITS_MICROSECONDS);     /* wait 0.28 ms after LED on */
    g_adc0.p_api->scanStart(g_adc0.p_ctrl);
    for (int i = 0; i < 1000; i++)                               /* poll until the scan ends  */
    {
        g_adc0.p_api->scanStatusGet(g_adc0.p_ctrl, &st);
        if (ADC_STATE_SCAN_IN_PROGRESS != st.state) { break; }
    }
    g_adc0.p_api->read(g_adc0.p_ctrl, ADC_CHANNEL_1, &raw);     /* AN001 = dust Vo           */
    R_BSP_SoftwareDelay(40, BSP_DELAY_UNITS_MICROSECONDS);      /* complete the 0.32 ms pulse */
    dust_led(false);
    taskEXIT_CRITICAL();
    return raw;
}

/*
 * One dust reading: 10 pulses, 10 ms apart (the datasheet's pulse period),
 * averaged to reduce noise. vTaskDelay between pulses lets other work run.
 *
 * Conversion: 12-bit ADC with a 3.3 V reference,
 *   pin mV    = raw x 3300 / 4095
 *   sensor mV = pin mV x 2   (undoes the 10k/10k divider)
 * Integer maths only (no floats needed).
 */
uint32_t dust_read_mv(void)
{
    uint32_t sum = 0;
    for (int i = 0; i < DUST_SAMPLES; i++)
    {
        sum += dust_one_sample();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    uint32_t raw = sum / DUST_SAMPLES;
    g_dust_raw = (uint16_t) raw;
    return ((raw * 3300U / 4095U) * DUST_DIVIDER_X1000) / 1000U;
}
