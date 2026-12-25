#include "ms5611.h"
#include "hal.h"
#include <math.h>

#define CMD_RESET  0x1E
#define CMD_PROM   0xA0
#define CMD_D1     0x44                  /* OSR 1024: 2.28 ms worst case, shorter than one 4.8 ms sample period */
#define CMD_D2     0x54
#define CMD_ADC    0x00
#define TEMP_EVERY 8                     /* one temperature conversion per 8, the rest pressure */

static baro_prom_t s_prom;
static uint32_t s_d2;
static int32_t  s_press;
static int16_t  s_temp;
static uint8_t  s_running, s_count;

static void command(uint8_t c) { hal_spi(DEV_BARO, &c, 1, NULL, NULL, 0); }

/* CRC-4 from TE application note AN520; the checksum sits in the low 4 bits of word 7. */
uint8_t baro_crc4(const uint16_t prom[8])
{
    uint16_t rem = 0;
    for (int i = 0; i < 16; i++) {
        uint16_t w = (i / 2 == 7) ? (prom[7] & 0xFF00) : prom[i / 2];
        rem ^= (i & 1) ? (w & 0x00FF) : (w >> 8);
        for (int b = 0; b < 8; b++)
            rem = (uint16_t)((rem & 0x8000) ? (rem << 1) ^ 0x3000 : rem << 1);
    }
    return (rem >> 12) & 0x0F;
}

void baro_compensate(const baro_prom_t *p, uint32_t d1, uint32_t d2, int32_t *press_pa, int16_t *temp_cdeg)
{
    const uint16_t *c = p->c;
    int64_t dt   = (int64_t)d2 - ((int64_t)c[5] << 8);
    int64_t temp = 2000 + dt * c[6] / 8388608;
    int64_t off  = ((int64_t)c[2] << 16) + (int64_t)c[4] * dt / 128;
    int64_t sens = ((int64_t)c[1] << 15) + (int64_t)c[3] * dt / 256;
    if (temp < 2000) {                                    /* second order, below 20 C */
        int64_t t2 = dt * dt / 2147483648LL, d = (temp - 2000) * (temp - 2000);
        int64_t off2 = 5 * d / 2, sens2 = 5 * d / 4;
        if (temp < -1500) {
            int64_t k = (temp + 1500) * (temp + 1500);
            off2 += 7 * k;
            sens2 += 11 * k / 2;
        }
        temp -= t2; off -= off2; sens -= sens2;
    }
    *press_pa  = (int32_t)(((int64_t)d1 * sens / 2097152 - off) / 32768);   /* 0.01 mbar = 1 Pa */
    *temp_cdeg = (int16_t)temp;
}

float baro_altitude_m(float press_pa, float ref_pa)
{
    return 44330.0f * (1.0f - powf(press_pa / ref_pa, 0.190295f));
}

int baro_init(void)
{
    int all_same = 1;
    command(CMD_RESET);
    hal_delay_ms(5);
    for (int i = 0; i < 8; i++) {
        uint8_t h = (uint8_t)(CMD_PROM + 2 * i), b[2];
        hal_spi(DEV_BARO, &h, 1, NULL, b, 2);
        s_prom.c[i] = (uint16_t)(b[0] << 8 | b[1]);
        if (s_prom.c[i] != s_prom.c[0]) all_same = 0;
    }
    if (all_same)                                         /* bus stuck: an all-zero PROM would pass the CRC */
        return -1;
    if (baro_crc4(s_prom.c) != (s_prom.c[7] & 0x0F))
        return -2;
    s_d2 = 0; s_count = 0;
    s_running = CMD_D2;
    command(CMD_D2);
    return 0;
}

int baro_service(void)
{
    uint8_t h = CMD_ADC, b[3];
    int fresh = 0;
    hal_spi(DEV_BARO, &h, 1, NULL, b, 3);
    uint32_t adc = (uint32_t)b[0] << 16 | (uint32_t)b[1] << 8 | b[2];
    if (adc != 0) {                                       /* 0 = read before the conversion ended */
        if (s_running == CMD_D2) {
            s_d2 = adc;
        } else if (s_d2) {
            baro_compensate(&s_prom, adc, s_d2, &s_press, &s_temp);
            fresh = 1;
        }
    }
    s_running = (++s_count % TEMP_EVERY) ? CMD_D1 : CMD_D2;
    command(s_running);
    return fresh;
}

int32_t baro_pressure_pa(void) { return s_press; }
int16_t baro_temp_cdeg(void) { return s_temp; }
const baro_prom_t *baro_prom(void) { return &s_prom; }
