/* sim_hal.c - the three SPI chips as the drivers see them, so the unmodified firmware core runs on a PC.
 * The register maps and command sets follow the datasheets; timing is modelled where the firmware relies on it. */
#include "sim_hal.h"
#include "hal.h"
#include "ms5611.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

sim_input_t sim_in;
double   sim_time_ms;
uint8_t *sim_flash;
int      sim_flash_faults, sim_can_frames, sim_serial_lines, sim_imu_dead, sim_prom_bad;
uint8_t  sim_can_last[2][8];
uint32_t sim_captured;
static uint8_t *s_cap; static uint32_t s_cap_n;
static char s_rx[64]; static unsigned s_rx_r, s_rx_w;
static uint8_t s_imu[128];
static double s_flash_ready, s_conv_done; static int s_wel, s_conv;
/* example coefficients from the MS5611 datasheet; the checksum is filled in */
static baro_prom_t s_prom = { { 0x0000, 40127, 36924, 23317, 23282, 33464, 28312, 0x5A00 } };

void sim_reset(int erase)
{
    if (!sim_flash) { sim_flash = malloc(1u << 24); erase = 1; }
    if (erase) memset(sim_flash, 0xFF, 1u << 24);
    sim_in = (sim_input_t){ .acc_g = { 1, 0, 0 }, .press_pa = 101325, .temp_c = 21 };
    sim_time_ms = s_flash_ready = s_conv_done = 0;
    sim_flash_faults = sim_can_frames = sim_serial_lines = sim_imu_dead = sim_prom_bad = s_wel = s_conv = 0;
    memset(s_imu, 0, sizeof s_imu);
    s_imu[0x0F] = 0x6C;
    s_prom.c[7] = 0x5A00; s_prom.c[7] |= baro_crc4(s_prom.c);
    s_cap = NULL; s_rx_r = s_rx_w = 0;
}

void sim_serial_send(const char *s) { while (*s) s_rx[s_rx_w++ % sizeof s_rx] = *s++; }
void sim_serial_capture(uint8_t *b, uint32_t cap) { s_cap = b; s_cap_n = cap; sim_captured = 0; }

static int16_t count(double v, double lsb)
{
    double c = round(v / lsb);
    return (int16_t)(c > 32767 ? 32767 : c < -32768 ? -32768 : c);
}

static void imu_xfer(const uint8_t *h, const uint8_t *tx, uint8_t *rx, size_t n)
{
    uint8_t reg = h[0] & 0x7F;
    if (sim_imu_dead) { if (rx) memset(rx, 0xFF, n); return; }
    if (h[0] & 0x80) {
        if (reg == 0x22) {
            /* the scale depends on what the firmware configured: a wrong range setting shows up as wrong data */
            static const double afs[4] = { 4, 32, 8, 16 }, gfs[4] = { 250, 500, 1000, 2000 };
            double al = afs[s_imu[0x10] >> 2 & 3] * 0.0305 / 1000, gl = gfs[s_imu[0x11] >> 2 & 3] * 0.035 / 1000;
            int16_t v[6];
            for (int i = 0; i < 3; i++) { v[i] = count(sim_in.gyr_dps[i], gl); v[3 + i] = count(sim_in.acc_g[i], al); }
            memcpy(s_imu + 0x22, v, 12);
        }
        memcpy(rx, s_imu + reg, n);
    } else for (size_t i = 0; i < n; i++) {
        if (reg == 0x12 && (tx[i] & 1)) { memset(s_imu + 0x10, 0, 10); s_imu[0x12] = 0x04; }
        else s_imu[(reg + i) & 0x7F] = tx[i];
    }
}

static uint32_t baro_d1(double pa, uint32_t d2)          /* invert the datasheet formula by bisection */
{
    uint32_t lo = 1, hi = (1u << 24) - 1;
    while (lo < hi) {
        uint32_t m = (lo + hi) / 2; int32_t p; int16_t t;
        baro_compensate(&s_prom, m, d2, &p, &t);
        if (p < pa) lo = m + 1; else hi = m;
    }
    return lo;
}

static void baro_xfer(const uint8_t *h, uint8_t *rx, size_t n)
{
    uint8_t c = h[0];
    if (c >= 0xA0 && c <= 0xAE) {
        uint16_t w = s_prom.c[(c - 0xA0) / 2];
        if (sim_prom_bad && c == 0xA4) w ^= 0x0010;
        rx[0] = (uint8_t)(w >> 8); rx[1] = (uint8_t)w;
    } else if (c == 0x44 || c == 0x54) {
        s_conv = c; s_conv_done = sim_time_ms + 2.28;
    } else if (c == 0x00 && n == 3) {
        uint32_t v = 0;
        double dt = (sim_in.temp_c * 100 - 2000) * 8388608 / 28312;
        uint32_t d2 = (uint32_t)(33464.0 * 256 + dt);
        if (s_conv && sim_time_ms >= s_conv_done) v = s_conv == 0x54 ? d2 : baro_d1(sim_in.press_pa, d2);
        s_conv = 0;
        rx[0] = (uint8_t)(v >> 16); rx[1] = (uint8_t)(v >> 8); rx[2] = (uint8_t)v;
    }
}

static void flash_xfer(const uint8_t *h, size_t nh, const uint8_t *tx, uint8_t *rx, size_t n)
{
    int busy = sim_time_ms < s_flash_ready;
    uint32_t a = nh == 4 ? (uint32_t)h[1] << 16 | (uint32_t)h[2] << 8 | h[3] : 0;
    if (busy && h[0] != 0x05) { sim_flash_faults++; return; }
    switch (h[0]) {
    case 0x9F: rx[0] = 0xEF; rx[1] = 0x40; rx[2] = 0x18; break;
    case 0x05: rx[0] = (uint8_t)(busy ? 1 : 0); if (busy) sim_time_ms += 0.01; break;
    case 0x06: s_wel = 1; break;
    case 0x03: memcpy(rx, sim_flash + a, n); break;
    case 0x02:
        if (!s_wel) { sim_flash_faults++; break; }
        for (size_t i = 0; i < n; i++) {
            uint8_t *p = sim_flash + ((a & ~0xFFu) | ((a + i) & 0xFF));
            if (tx[i] & ~*p) sim_flash_faults++;
            *p &= tx[i];
        }
        s_wel = 0; s_flash_ready = sim_time_ms + 3.0;     /* worst-case page program time */
        break;
    case 0xC7:
        if (!s_wel) { sim_flash_faults++; break; }
        memset(sim_flash, 0xFF, 1u << 24); s_wel = 0; s_flash_ready = sim_time_ms + 50;
        break;
    default: break;
    }
}

void hal_spi(spi_dev_t d, const uint8_t *h, size_t nh, const uint8_t *tx, uint8_t *rx, size_t n)
{
    if (d == DEV_IMU) imu_xfer(h, tx, rx, n);
    else if (d == DEV_BARO) baro_xfer(h, rx, n);
    else flash_xfer(h, nh, tx, rx, n);
}
uint32_t hal_us(void) { return (uint32_t)(uint64_t)(sim_time_ms * 1000); }
uint32_t hal_ms(void) { return (uint32_t)sim_time_ms; }
void hal_delay_ms(uint32_t ms) { sim_time_ms += ms; }
uint16_t hal_vbat_mv(void) { return 7900; }
void hal_leds(int r, int e) { (void)r; (void)e; }
void hal_can_send(uint16_t id, const uint8_t d[8]) { sim_can_frames++; if (id == 0x100 || id == 0x101) memcpy(sim_can_last[id & 1], d, 8); }
void hal_watchdog(void) {}
int  hal_serial_getc(void) { return s_rx_r == s_rx_w ? -1 : s_rx[s_rx_r++ % sizeof s_rx]; }
void hal_serial_write(const uint8_t *b, size_t n)
{
    if (n && b[n - 1] == '\n') sim_serial_lines++;
    for (size_t i = 0; s_cap && i < n && sim_captured < s_cap_n; i++) s_cap[sim_captured++] = b[i];
}
