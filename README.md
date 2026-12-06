# Air Quality Monitoring + Smart Dust Suppression

A dust-versus-smoke detecting mist controller on the **Renesas RA6E2** (QuickConnect Beginner's Kit, QC-BEKITPOC2Z), built for **EEE G512 Embedded Systems Design** at BITS Pilani, K.K. Birla Goa Campus.

The system sprays a water mist only when the air is dusty, and sounds an alarm instead when it detects smoke or gas.

- **Dust** (high particles, normal gas): a 20 s mist burst, at a rate set by the dust level, then a lockout
- **Smoke or gas** (high gas reading): the buzzer beeps and the mist never sprays
- **Already humid** (80 %RH or more): no spray

![Complete build](docs/images/demo_build.jpg)

The full project report is in [`docs/Air_Quality_Monitoring_and_Smart_Dust_Suppression_Report.pdf`](docs/Air_Quality_Monitoring_and_Smart_Dust_Suppression_Report.pdf).

## Hardware

| Part | Connection |
| --- | --- |
| Renesas RA6E2 board (R7FA6E2BB3CFM) | USB power, on-board J-Link |
| HS4001 Pmod (temperature, humidity) | I2C 0x54 on PMOD2 (P100 SCL, P101 SDA) |
| MQ-135 gas sensor, 5 V | AO → 10 kΩ + 10 kΩ divider → A0 (P000) |
| Sharp GP2Y1010AU0F dust sensor, 5 V | Vo → 10 kΩ + 10 kΩ divider → A1 (P001); LED via 1 kΩ + 2N2222 on D7 (P008); 150 Ω + 220 µF LED supply |
| 1.3" OLED, SH1106 | I2C 0x3C on the same bus, 3V3 |
| Active buzzer, 5 V | 1 kΩ + 2N2222 on D3 (P408) |
| USB ultrasonic mist maker, 5 V, 108 kHz | BAT+ → 5 V, BAT− → 2N2222 collector; base via 300 Ω from D2 (P105); 470 µF across 5 V |

Every RA6E2 signal pin is 3.3 V only. The 5 V analog outputs are halved by the dividers, and the code multiplies by 2. Keep the mist module's own USB-C port unplugged, because its ground would bypass the transistor switch.

![Breadboard layout](docs/images/breadboard_layout.png)

The drawing shows 330 Ω for the mist base resistor; the build uses 300 Ω.

## Source files (`src/`)

| File | What it does |
| --- | --- |
| `new_thread0_entry.c` | FreeRTOS thread: reads the HS4001, MQ-135 and dust sensor, runs the gas alarm and buzzer, calls the mist control, draws the OLED |
| `mist.c`, `mist.h` | Mist control state machine: dust average, hysteresis, 20 s burst, lockout, settle time, three mist rates, OLED status line |
| `dust.c`, `dust.h` | GP2Y1010 driver: 10 LED pulses, sample at 0.28 ms, average, divider undone |
| `oled.c`, `oled.h` | SH1106 driver on the shared I2C bus: 8 × 128 framebuffer, 5×7 font, 21 characters × 8 rows |
| `app_pins.h` | Pin names |

## Building

Tools: e² studio, FSP 6.6.0, FreeRTOS, LLVM for ARM 22.1.0.

1. Create an RA C project for **R7FA6E2BB3CFM** with FreeRTOS, and add a thread `new_thread0` (stack 2048, raise to 4096 if `snprintf` faults).
2. In the FSP configurator:
   - **Stacks:** add HS400X on `rm_comms_i2c` (device 0x54, callback `hs400x_comms_i2c_callback`) on a shared bus over `r_iic_b_master`, channel 0, 100 kHz. Add a second I2C device for the OLED (0x3C, callback `oled_i2c_callback`) on the same bus with **Use**, not New.
   - **ADC:** `g_adc0` (`r_adc`), 12-bit, single scan, channels 0 and 1.
   - **Clocks:** PLL 200 MHz, I3CCLK = PLL / 2 (100 MHz).
   - **FreeRTOS common:** enable mutexes, recursive mutexes and counting semaphores.
   - **Pins:** IIC on the I3C rows (P100, P101); disable SCI0 (it claims P100/P101 by default); P105 and P408 as output, initial low.
3. Generate project content, copy the files in `src/` into the project's `src` folder, then build and flash.
4. Power the board up in clean air. The dust baseline is taken from the first 15 readings, and the MQ-135 needs 2–3 minutes to warm up.

## Main settings

| Setting | Value | Where |
| --- | --- | --- |
| Gas alarm on / off | above 1000 mV for 2 readings / below 800 mV | `new_thread0_entry.c` |
| Gas warm-up | 120 loops (about 2–3 min) | `GAS_WARMUP_LOOPS` |
| Mist on / clear | dust average above 50 / below 25 | `DUST_ON_UG`, `DUST_OFF_UG` in `mist.c` |
| Mist rate levels | L2 above 100, L3 above 200 | `LEVEL2_UG`, `LEVEL3_UG` |
| Burst / lockout / settle | 20 s / 60 s (30 s after L3) / 30 s | `mist.c` |
| Humidity skip | 80 %RH | `RH_SKIP_PCT` |

All thresholds are starting values from bench readings and should be tuned for each sensor unit.

## Team

Vivaan Muttoo · Lakshya Sajnani · Rithvik Perruri · Aaron Sebastian · Soumitra Kulkarni
