#ifndef OLED_H
#define OLED_H
#include <stdint.h>

void oled_init(void);
void oled_clear(void);
void oled_print(uint8_t row, const char *text);   /* row 0-7, 21 chars */
void oled_flush(void);

#endif
