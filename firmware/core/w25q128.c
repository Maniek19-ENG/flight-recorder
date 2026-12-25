#include "w25q128.h"
#include "hal.h"

static void write_enable(void) { uint8_t c = 0x06; hal_spi(DEV_FLASH, &c, 1, NULL, NULL, 0); }

int flash_init(void)
{
    uint8_t c = 0xAB, id[3];
    hal_spi(DEV_FLASH, &c, 1, NULL, NULL, 0);             /* leave power-down, if it was left there */
    hal_delay_ms(1);
    c = 0x9F;
    hal_spi(DEV_FLASH, &c, 1, NULL, id, 3);
    return (id[2] == 0x18 && id[0] != 0x00 && id[0] != 0xFF) ? 0 : -1;
}

int flash_busy(void)
{
    uint8_t c = 0x05, s = 0;
    hal_spi(DEV_FLASH, &c, 1, NULL, &s, 1);
    return s & 1;
}

void flash_program_page(uint32_t page, const uint8_t data[FLASH_PAGE])
{
    uint8_t h[4] = { 0x02, (uint8_t)(page >> 8), (uint8_t)page, 0 };
    write_enable();
    hal_spi(DEV_FLASH, h, 4, data, NULL, FLASH_PAGE);
}

void flash_read(uint32_t addr, uint8_t *buf, uint32_t n)
{
    uint8_t h[4] = { 0x03, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr };
    hal_spi(DEV_FLASH, h, 4, NULL, buf, n);
}

void flash_erase_chip(void)
{
    uint8_t c = 0xC7;
    write_enable();
    hal_spi(DEV_FLASH, &c, 1, NULL, NULL, 0);
}

static int page_blank(uint32_t page)
{
    uint8_t b[32];
    for (uint32_t off = 0; off < FLASH_PAGE; off += sizeof b) {
        flash_read(page * FLASH_PAGE + off, b, sizeof b);
        for (unsigned i = 0; i < sizeof b; i++)
            if (b[i] != 0xFF) return 0;
    }
    return 1;
}

/* Pages are always written in order, so the used / blank border can be found by bisection. */
uint32_t flash_first_free_page(void)
{
    uint32_t lo = 0, hi = FLASH_PAGES;
    while (lo < hi) {
        uint32_t mid = (lo + hi) / 2;
        if (page_blank(mid)) hi = mid; else lo = mid + 1;
    }
    return lo;
}
