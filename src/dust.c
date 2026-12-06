#include <stdbool.h>
#include "dust.h"
#include "app_pins.h"
#include "common_data.h"
#include "new_thread0.h"

#define DUST_SAMPLES        10
#define DUST_DIVIDER_X1000  2000   /* 10k + 10k divider */

volatile uint16_t g_dust_raw = 0;

static void dust_led(bool on)
{
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_DUST_LED, on ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

void dust_init(void)
{
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_DUST_LED,
                    IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    dust_led(false);
}

/* 0.32 ms LED pulse, sample Vo 0.28 ms after LED on */
static uint16_t dust_one_sample(void)
{
    adc_status_t st;
    uint16_t raw = 0;

    taskENTER_CRITICAL();
    dust_led(true);
    R_BSP_SoftwareDelay(280, BSP_DELAY_UNITS_MICROSECONDS);
    g_adc0.p_api->scanStart(g_adc0.p_ctrl);
    for (int i = 0; i < 1000; i++)
    {
        g_adc0.p_api->scanStatusGet(g_adc0.p_ctrl, &st);
        if (ADC_STATE_SCAN_IN_PROGRESS != st.state) { break; }
    }
    g_adc0.p_api->read(g_adc0.p_ctrl, ADC_CHANNEL_1, &raw);
    R_BSP_SoftwareDelay(40, BSP_DELAY_UNITS_MICROSECONDS);
    dust_led(false);
    taskEXIT_CRITICAL();
    return raw;
}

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
