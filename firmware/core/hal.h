/* hal.h - everything the recorder needs from the outside world.
 * target/hal_stm32f072.c implements it on the board, test/sim_hal.c on a PC. */
#ifndef HAL_H
#define HAL_H
#include <stddef.h>
#include <stdint.h>

typedef enum { DEV_IMU, DEV_BARO, DEV_FLASH } spi_dev_t;

/* One chip-select-low transaction: send hdr, then clock n bytes (tx may be NULL = zeros, rx may be NULL). */
void     hal_spi(spi_dev_t dev, const uint8_t *hdr, size_t nhdr, const uint8_t *tx, uint8_t *rx, size_t n);
uint32_t hal_ms(void);
uint32_t hal_us(void);
void     hal_delay_ms(uint32_t ms);
uint16_t hal_vbat_mv(void);
void     hal_leds(int rec, int err);
void     hal_can_send(uint16_t id, const uint8_t data[8]);
void     hal_serial_write(const uint8_t *buf, size_t n);
int      hal_serial_getc(void);          /* -1 = nothing waiting */
void     hal_watchdog(void);
#endif
