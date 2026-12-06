#include <stdio.h>
#include "new_thread0.h"
#include "common_data.h"
#include "app_pins.h"
#include "oled.h"
#include "dust.h"
#include "mist.h"

#define MQ_DIVIDER_X1000  2000   /* 10k + 10k divider */
#define GAS_ALERT_MV      1000
#define GAS_CLEAR_MV      800
#define GAS_CONFIRM       2
#define GAS_WARMUP_LOOPS  120    /* ~2-3 min heater warm-up */

volatile float    g_temp_c       = 0;
volatile float    g_rh_pct       = 0;
volatile int      g_hs_reads     = 0;
volatile int      g_hs_errors    = 0;
volatile uint16_t g_mq_raw       = 0;
volatile uint32_t g_mq_mv        = 0;
volatile int      g_step         = 0;
volatile uint32_t g_dust_mv      = 0;
volatile uint32_t g_dust_base_mv = 0;
volatile int32_t  g_dust_ugm3    = 0;
volatile int      g_gas_alarm    = 0;
volatile int      g_loops        = 0;

static int           dust_base_n   = 0;
static uint32_t      dust_base_sum = 0;
static int           gas_above     = 0;
static volatile bool hs_done       = false;

void hs400x_comms_i2c_callback(rm_hs400x_callback_args_t *p_args)
{
    if (p_args->event == RM_HS400X_EVENT_SUCCESS) { hs_done = true; }
    else                                          { g_hs_errors++; }
}

static void wait_done(void)
{
    for (int i = 0; i < 200 && !hs_done; i++) { vTaskDelay(pdMS_TO_TICKS(1)); }
    hs_done = false;
}

/* Must run before RM_HS400X_Open */
static void i2c_bus_setup(void)
{
    i2c_master_instance_t *p_drv =
        (i2c_master_instance_t *) g_comms_i2c_bus0_extended_cfg.p_driver_instance;

    p_drv->p_api->open(p_drv->p_ctrl, p_drv->p_cfg);

#if BSP_CFG_RTOS
    if (NULL != g_comms_i2c_bus0_extended_cfg.p_blocking_semaphore)
    {
        *(g_comms_i2c_bus0_extended_cfg.p_blocking_semaphore->p_semaphore_handle) =
            xSemaphoreCreateCountingStatic((UBaseType_t) 1, (UBaseType_t) 0,
                g_comms_i2c_bus0_extended_cfg.p_blocking_semaphore->p_semaphore_memory);
    }
    if (NULL != g_comms_i2c_bus0_extended_cfg.p_bus_recursive_mutex)
    {
        *(g_comms_i2c_bus0_extended_cfg.p_bus_recursive_mutex->p_mutex_handle) =
            xSemaphoreCreateRecursiveMutexStatic(
                g_comms_i2c_bus0_extended_cfg.p_bus_recursive_mutex->p_mutex_memory);
    }
#endif
}

static void mq_adc_setup(void)
{
    g_adc0.p_api->open(g_adc0.p_ctrl, g_adc0.p_cfg);
    g_adc0.p_api->scanCfg(g_adc0.p_ctrl, g_adc0.p_channel_cfg);
}

static void mq_adc_read(void)
{
    adc_status_t status;
    uint16_t     raw = 0;

    g_adc0.p_api->scanStart(g_adc0.p_ctrl);
    for (int i = 0; i < 100; i++)
    {
        g_adc0.p_api->scanStatusGet(g_adc0.p_ctrl, &status);
        if (ADC_STATE_SCAN_IN_PROGRESS != status.state) { break; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    g_adc0.p_api->read(g_adc0.p_ctrl, ADC_CHANNEL_0, &raw);

    g_mq_raw = raw;
    g_mq_mv  = ((uint32_t) raw * 3300U / 4095U) * MQ_DIVIDER_X1000 / 1000U;
}

static void gas_alarm_update(void)
{
    g_loops++;

    if (g_loops <= GAS_WARMUP_LOOPS)
    {
        g_gas_alarm = 0;
        gas_above   = 0;
    }
    else if (!g_gas_alarm)
    {
        gas_above = (g_mq_mv > GAS_ALERT_MV) ? gas_above + 1 : 0;
        if (gas_above >= GAS_CONFIRM) { g_gas_alarm = 1; }
    }
    else if (g_mq_mv < GAS_CLEAR_MV)
    {
        g_gas_alarm = 0;
        gas_above   = 0;
    }

    bool beep = g_gas_alarm && (g_loops & 1);
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_BUZZER, beep ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

static void dust_update(void)
{
    g_dust_mv = dust_read_mv();
    if (dust_base_n < DUST_BASELINE_N)
    {
        dust_base_sum += g_dust_mv;
        dust_base_n++;
        g_dust_base_mv = dust_base_sum / dust_base_n;
    }
    int32_t dd = ((int32_t) g_dust_mv - (int32_t) g_dust_base_mv) * 17 / 100;
    g_dust_ugm3 = (dd > 0) ? dd : 0;
}

static void display_update(void)
{
    char line[22];
    int  t10 = (int) (g_temp_c * 10.0f + 0.5f);
    int  h10 = (int) (g_rh_pct * 10.0f + 0.5f);

    oled_print(0, "AIR QUALITY");
    if (g_loops <= GAS_WARMUP_LOOPS) { oled_print(1, "Gas: warming up"); }
    else if (g_gas_alarm)            { oled_print(1, "!! GAS ALARM !!"); }
    else                             { oled_print(1, "Gas: OK"); }

    snprintf(line, sizeof line, "Temp : %d.%d C", t10 / 10, t10 % 10);
    oled_print(2, line);
    snprintf(line, sizeof line, "Humid: %d.%d %%", h10 / 10, h10 % 10);
    oled_print(3, line);
    snprintf(line, sizeof line, "Dust : %ld ug/m3", (long) g_dust_ugm3);
    oled_print(4, line);
    mist_status(line, sizeof line);
    oled_print(5, line);
    snprintf(line, sizeof line, "Gas AO : %lu mV", (unsigned long) g_mq_mv);
    oled_print(6, line);
    snprintf(line, sizeof line, "Dust base: %lu mV", (unsigned long) g_dust_base_mv);
    oled_print(7, line);
    oled_flush();
}

void new_thread0_entry(void *pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    rm_hs400x_raw_data_t raw;
    rm_hs400x_data_t     data;
    bool                 led = false;

    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_LED1,   IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_LED2,   IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_BUZZER, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);

    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED2, BSP_IO_LEVEL_HIGH);
    g_step = 1;
    vTaskDelay(pdMS_TO_TICKS(1000));

    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_I2C_PU_SCL, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_I2C_PU_SDA, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH);

    g_step = 2;
    i2c_bus_setup();
    RM_HS400X_Open(&g_hs400x_sensor0_ctrl, &g_hs400x_sensor0_cfg);
    mq_adc_setup();
    dust_init();
    mist_init();
    oled_init();

    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED2, BSP_IO_LEVEL_LOW);
    g_step = 3;

    while (1)
    {
        RM_HS400X_MeasurementStart(&g_hs400x_sensor0_ctrl);
        wait_done();
        vTaskDelay(pdMS_TO_TICKS(50));
        RM_HS400X_Read(&g_hs400x_sensor0_ctrl, &raw);
        wait_done();

        if (RM_HS400X_DataCalculate(&g_hs400x_sensor0_ctrl, &raw, &data) == FSP_SUCCESS)
        {
            g_temp_c = data.temperature.integer_part + data.temperature.decimal_part / 100.0f;
            g_rh_pct = data.humidity.integer_part    + data.humidity.decimal_part    / 100.0f;
            g_hs_reads++;
        }

        mq_adc_read();
        gas_alarm_update();

        led = !led;
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED1, led ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
        g_step = 4;

        dust_update();
        mist_update(g_dust_ugm3, dust_base_n >= DUST_BASELINE_N, g_gas_alarm, g_rh_pct);
        display_update();

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
