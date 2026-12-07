/*
 * oled.h - driver for the 1.3" 128x64 OLED with an SH1106 controller,
 * on the shared I2C bus at 7-bit address 0x3C (g_comms_i2c_device1).
 *
 * Text only: 8 rows x 21 characters, 5x7 font. Drawing goes into a RAM
 * framebuffer; oled_flush() sends it to the panel.
 */
#ifndef OLED_H
#define OLED_H
#include <stdint.h>

void oled_init(void);                             /* open the I2C device, initialise the panel, clear it */
void oled_clear(void);                            /* clear the framebuffer (RAM only)                    */
void oled_print(uint8_t row, const char *text);   /* write text into row 0-7, padded to 21 characters    */
void oled_flush(void);                            /* send the framebuffer to the panel, page by page     */

#endif
