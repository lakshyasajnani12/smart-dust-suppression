#ifndef APP_PINS_H
#define APP_PINS_H
#include "bsp_api.h"

#define PIN_LED1        BSP_IO_PORT_01_PIN_04   /* P104 */
#define PIN_LED2        BSP_IO_PORT_01_PIN_12   /* P112 */

#define PIN_I2C_PU_SCL  BSP_IO_PORT_04_PIN_00   /* P400, I2C pull-up enable */
#define PIN_I2C_PU_SDA  BSP_IO_PORT_04_PIN_01   /* P401, I2C pull-up enable */

#define PIN_MIST        BSP_IO_PORT_01_PIN_05   /* D2 P105 */
#define PIN_BUZZER      BSP_IO_PORT_04_PIN_08   /* D3 P408 */
#define PIN_DUST_LED    BSP_IO_PORT_00_PIN_08   /* D7 P008 */

#endif
