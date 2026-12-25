/* W25Q128 (or a pin-compatible 128 Mbit) SPI NOR flash. */
#ifndef W25Q128_H
#define W25Q128_H
#include <stdint.h>
#define FLASH_PAGE   256u
#define FLASH_PAGES  65536u

int      flash_init(void);                                   /* 0 = ok, -1 = no 128 Mbit part found */
int      flash_busy(void);
void     flash_program_page(uint32_t page, const uint8_t data[FLASH_PAGE]);   /* only when not busy */
void     flash_read(uint32_t addr, uint8_t *buf, uint32_t n);
void     flash_erase_chip(void);                             /* returns at once; poll flash_busy() */
uint32_t flash_first_free_page(void);                        /* FLASH_PAGES = full */
#endif
