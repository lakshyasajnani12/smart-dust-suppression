/*
 * new_thread0_entry.c - the project's single FreeRTOS thread.
 *
 * Start-up (order matters):
 *   1. LEDs and buzzer as outputs, LOW; LED2 on = thread started.
 *   2. P400/P401 HIGH: powers the board's 2.2 kOhm I2C pull-ups.
 *   3. i2c_bus_setup(): open the IIC driver and create the shared bus's RTOS
 *      semaphore and mutex. Must run BEFORE RM_HS400X_Open.
 *   4. HS4001, ADC (MQ-135 + dust), dust LED, mist, OLED.
 *   5. LED2 off = everything opened.
 *
 * Main loop, about every 1.2 s:
 *   HS4001 temperature/humidity -> MQ-135 gas -> gas alarm + buzzer ->
 *   dust reading -> mist decision -> OLED -> wait 1 s.
 *
 * FSP configuration this code relies on:
 *   - I2C: g_i2c_master0 (r_iic_b_master), channel 0, 100 kHz, pins P100/P101;
 *     g_comms_i2c_bus0 shared bus; g_hs400x_sensor0 on device 0x54
 *     (callback hs400x_comms_i2c_callback); g_comms_i2c_device1 for the OLED
 *     at 0x3C (callback oled_i2c_callback). I3CCLK = PLL / 2 = 100 MHz.
 *   - ADC: g_adc0 (r_adc), unit 0, 12-bit, single scan, channels 0 and 1
 *     (AN000 = P000 MQ-135, AN001 = P001 dust).
 *   - FreeRTOS: mutexes, recursive mutexes and counting semaphores enabled.
 */
#include <stdio.h>
#include "new_thread0.h"
#include "common_data.h"
#include "app_pins.h"
#include "oled.h"
#include "dust.h"
#include "mist.h"

/* MQ-135 analog output: AO -> 10k -> P000 -> 10k -> GND, so AO = pin x 2. */
#define MQ_DIVIDER_X1000  2000

/* Gas alarm. The MQ-135 reads ~430-500 mV in clean air once warm.
   Alarm ON after GAS_CONFIRM readings in a row above GAS_ALERT_MV;
   OFF again below GAS_CLEAR_MV (hysteresis: CLEAR must stay below ALERT). */
#define GAS_ALERT_MV      1000
#define GAS_CLEAR_MV      800
#define GAS_CONFIRM       2
/* The heater reads 4.4-4.7 V for the first minutes after power-on, so the
   first 120 loops (~2.5 min) are ignored. Use 5 for quick bench tests. */
#define GAS_WARMUP_LOOPS  120

/* Values to watch in the e2 studio Expressions view */
volatile float    g_temp_c       = 0;   /* temperature, deg C                  */
volatile float    g_rh_pct       = 0;   /* relative humidity, %                */
volatile int      g_hs_reads     = 0;   /* good HS4001 readings                */
volatile int      g_hs_errors    = 0;   /* failed HS4001 I2C transfers         */
volatile uint16_t g_mq_raw       = 0;   /* MQ-135 raw ADC value, 0..4095       */
volatile uint32_t g_mq_mv        = 0;   /* MQ-135 AO voltage, mV               */
volatile int      g_step         = 0;   /* start-up progress; 4 = loop running */
volatile uint32_t g_dust_mv      = 0;   /* dust sensor Vo, mV                  */
volatile uint32_t g_dust_base_mv = 0;   /* clean-air baseline, mV              */
volatile int32_t  g_dust_ugm3    = 0;   /* relative dust level                 */
volatile int      g_gas_alarm    = 0;   /* 1 = gas alarm active                */
volatile int      g_loops        = 0;   /* loops since power-on                */

static int           dust_base_n   = 0;      /* baseline readings taken so far */
static uint32_t      dust_base_sum = 0;
static int           gas_above     = 0;      /* readings in a row above ALERT  */
static volatile bool hs_done       = false;  /* set by the HS4001 I2C callback */

/* HS4001 I2C callback (set in the FSP configurator). */
void hs400x_comms_i2c_callback(rm_hs400x_callback_args_t *p_args)
{
    if (p_args->event == RM_HS400X_EVENT_SUCCESS) { hs_done = true; }
    else                                          { g_hs_errors++; }
}

/* Wait up to 200 ms for the HS4001 callback. */
static void wait_done(void)
{
    for (int i = 0; i < 200 && !hs_done; i++) { vTaskDelay(pdMS_TO_TICKS(1)); }
    hs_done = false;
}

/*
 * Open the shared I2C bus by hand. With FreeRTOS, the rm_comms_i2c shared
 * bus needs a counting semaphore (signals "transfer finished") and a
 * recursive mutex (one device on the bus at a time). They are created here
 * from the static memory FSP generated. Without this, RM_HS400X_Open stops
 * in an assert inside xQueueTakeMutexRecursive. Must run before
 * RM_HS400X_Open and oled_init.
 */
static void i2c_bus_setup(void)
{
    i2c_master_instance_t *p_drv =
        (i2c_master_instance_t *) g_comms_i2c_bus0_extended_cfg.p_driver_instance;

    p_drv->p_api->open(p_drv->p_ctrl, p_drv->p_cfg);     /* IIC channel 0, 100 kHz */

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

/* ADC set-up: open unit 0 and apply the channel configuration
   (single scan of channels 0 and 1). */
static void mq_adc_setup(void)
{
    g_adc0.p_api->open(g_adc0.p_ctrl, g_adc0.p_cfg);
    g_adc0.p_api->scanCfg(g_adc0.p_ctrl, g_adc0.p_channel_cfg);
}

/* One MQ-135 reading from ADC channel 0 (AN000 = P000).
   pin mV = raw x 3300 / 4095 (12-bit, 3.3 V reference), then x 2 for the divider. */
static void mq_adc_read(void)
{
    adc_status_t status;
    uint16_t     raw = 0;

    g_adc0.p_api->scanStart(g_adc0.p_ctrl);
    for (int i = 0; i < 100; i++)                      /* wait for the scan, max ~100 ms */
    {
        g_adc0.p_api->scanStatusGet(g_adc0.p_ctrl, &status);
        if (ADC_STATE_SCAN_IN_PROGRESS != status.state) { break; }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    g_adc0.p_api->read(g_adc0.p_ctrl, ADC_CHANNEL_0, &raw);

    g_mq_raw = raw;
    g_mq_mv  = ((uint32_t) raw * 3300U / 4095U) * MQ_DIVIDER_X1000 / 1000U;
}

/* Gas alarm with warm-up lock-out, confirmation and hysteresis.
   While the alarm holds, the buzzer is on in odd loops: ~1 s on, ~1 s off. */
static void gas_alarm_update(void)
{
    g_loops++;

    if (g_loops <= GAS_WARMUP_LOOPS)                    /* heater still warming up */
    {
        g_gas_alarm = 0;
        gas_above   = 0;
    }
    else if (!g_gas_alarm)                              /* alarm off: count high readings */
    {
        gas_above = (g_mq_mv > GAS_ALERT_MV) ? gas_above + 1 : 0;
        if (gas_above >= GAS_CONFIRM) { g_gas_alarm = 1; }
    }
    else if (g_mq_mv < GAS_CLEAR_MV)                    /* alarm on: clear only below CLEAR */
    {
        g_gas_alarm = 0;
        gas_above   = 0;
    }

    bool beep = g_gas_alarm && (g_loops & 1);
    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_BUZZER, beep ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
}

/* Dust: read Vo, average the first DUST_BASELINE_N readings as the clean-air
   baseline, then dust = max(0, (Vo - baseline) x 0.17). The 0.17 slope comes
   from the common GP2Y1010 formula (0.17 x V - 0.1 mg/m3). The result is a
   relative level, not calibrated PM2.5. */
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

/* Redraw all 8 OLED rows. No float printf (not supported by the toolchain
   set-up): values are printed as integers x10 with the decimal point added. */
static void display_update(void)
{
    char line[22];                                      /* 21 characters + '\0' */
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
    mist_status(line, sizeof line);                     /* mist state and its reason */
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

    /* GPIO set-up: outputs, initial level LOW (buzzer silent while booting) */
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_LED1,   IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_LED2,   IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_BUZZER, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_LOW);

    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED2, BSP_IO_LEVEL_HIGH);   /* LED2 on: thread started */
    g_step = 1;
    vTaskDelay(pdMS_TO_TICKS(1000));

    /* Power the I2C pull-ups: P400/P401 as outputs, initial level HIGH */
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_I2C_PU_SCL, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH);
    R_IOPORT_PinCfg(&g_ioport_ctrl, PIN_I2C_PU_SDA, IOPORT_CFG_PORT_DIRECTION_OUTPUT | IOPORT_CFG_PORT_OUTPUT_HIGH);

    /* Sensor and peripheral initialisation (I2C bus first) */
    g_step = 2;
    i2c_bus_setup();
    RM_HS400X_Open(&g_hs400x_sensor0_ctrl, &g_hs400x_sensor0_cfg);    /* HS4001 at 0x54 */
    mq_adc_setup();
    dust_init();
    mist_init();
    oled_init();                                                      /* OLED at 0x3C   */

    R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED2, BSP_IO_LEVEL_LOW);    /* LED2 off: all opened */
    g_step = 3;

    while (1)
    {
        /* HS4001 (No-Hold mode): start a measurement, wait for the I2C
           callback, allow 50 ms for the conversion, read the result, wait
           again, then convert to deg C and %RH. */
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

        led = !led;                                                   /* LED1 blinks: loop alive */
        R_IOPORT_PinWrite(&g_ioport_ctrl, PIN_LED1, led ? BSP_IO_LEVEL_HIGH : BSP_IO_LEVEL_LOW);
        g_step = 4;

        dust_update();
        mist_update(g_dust_ugm3, dust_base_n >= DUST_BASELINE_N, g_gas_alarm, g_rh_pct);
        display_update();

        vTaskDelay(pdMS_TO_TICKS(1000));                              /* loop period ~1.2 s */
    }
}
