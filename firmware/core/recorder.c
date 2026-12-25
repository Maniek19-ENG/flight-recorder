/* recorder.c - the application: calibrate, wait for launch, record, report. */
#include "recorder.h"
#include "crc.h"
#include "hal.h"
#include "logfmt.h"
#include "lsm6dso32.h"
#include "ms5611.h"
#include "w25q128.h"
#include <math.h>
#include <string.h>

#define G0            9.80665f
#define DEG           0.01745329f
#define DT            (1.0f / IMU_ODR_HZ) /* nominal; the filter uses the measured period */
#define CAL_SAMPLES   (2 * IMU_ODR_HZ)
#define RECS_PER_PAGE 8
#define RING_PAGES    24                 /* 6 KB of the 16 KB RAM: 0.92 s of history before launch */
#define TAIL_MS       3000               /* keep recording this long after landing */
#define TELEM_EVERY   (IMU_ODR_HZ / 10)

static union { log_rec_t rec[RECS_PER_PAGE]; uint8_t raw[FLASH_PAGE]; } s_ring[RING_PAGES];
static volatile uint8_t s_head, s_tail, s_fill;          /* page being filled, oldest page, records in head */
static uint8_t  s_recording, s_header_due, s_err;
static uint16_t s_seq, s_flight_no;
static uint32_t s_next_page, s_n, s_last_ms, s_last_us;
static float    s_ref_pa, s_sum[7];
static uint32_t s_press_n;
static est_t    s_est;
static flight_t s_fl;
static log_head_t s_head_page;

static uint8_t next(uint8_t i) { return (uint8_t)((i + 1) % RING_PAGES); }

const est_t *recorder_est(void) { return &s_est; }
const flight_t *recorder_flight(void) { return &s_fl; }
uint8_t recorder_errors(void) { return s_err; }
uint32_t recorder_next_page(void) { return s_next_page; }

static void calibration_reset(void)
{
    memset(s_sum, 0, sizeof s_sum);
    s_n = s_press_n = 0;
    s_fl.state = FL_CAL;
}

void recorder_init(void)
{
    s_head = s_tail = s_fill = s_recording = s_header_due = s_err = 0;
    s_seq = 0;
    s_next_page = FLASH_PAGES;
    memset(&s_fl, 0, sizeof s_fl);
    if (imu_init())   s_err |= ERR_IMU;
    if (baro_init())  s_err |= ERR_BARO;
    if (flash_init()) s_err |= ERR_FLASH;
    else {
        while (flash_busy()) hal_watchdog();
        s_next_page = flash_first_free_page();
        if (s_next_page >= FLASH_PAGES) s_err |= ERR_FULL;
    }
    s_last_ms = hal_ms();
    s_last_us = hal_us();
    calibration_reset();
}

/* ---- log ring ---------------------------------------------------------------------------------------------- */
static void ring_put(const log_rec_t *r)
{
    s_ring[s_head].rec[s_fill] = *r;
    if (++s_fill < RECS_PER_PAGE) return;
    uint8_t n = next(s_head);
    if (n == s_tail) {
        if (s_recording) { s_err |= ERR_OVERRUN; s_fill = 0; return; }   /* drop this page, keep the older data */
        s_tail = next(s_tail);                                          /* on the pad: forget the oldest page  */
    }
    s_head = n;
    s_fill = 0;
}

static void start_recording(void)
{
    if (s_err & (ERR_FLASH | ERR_FULL)) return;
    log_head_t *h = &s_head_page;
    memset(h, 0xFF, sizeof *h);
    h->magic = LOG_MAGIC; h->version = LOG_VERSION; h->flight_no = ++s_flight_no;
    h->start_ms = hal_ms();
    h->ref_pa = s_ref_pa; h->g_ref = s_est.g_ref;
    memcpy(h->up, s_est.up0, sizeof h->up);
    memcpy(h->gyro_bias, s_est.gyro_bias, sizeof h->gyro_bias);
    h->acc_g_per_lsb = IMU_ACC_G_PER_LSB; h->gyr_dps_per_lsb = IMU_GYR_DPS_PER_LSB;
    memcpy(h->baro_prom, baro_prom()->c, sizeof h->baro_prom);
    h->crc = crc16_ccitt(h, sizeof *h - 2);
    /* The ring is full after a long wait. Give up its oldest pages so new samples have room until the flash catches up;
     * without this a launch at the wrong moment lost eight samples. */
    while ((uint8_t)((s_tail + RING_PAGES - s_head - 1) % RING_PAGES) < 4) s_tail = next(s_tail);
    s_header_due = s_recording = 1;
}

static void stop_recording(void)
{
    if (s_fill) {                                         /* pad the last page with blank records */
        memset(&s_ring[s_head].rec[s_fill], 0xFF, (RECS_PER_PAGE - s_fill) * sizeof(log_rec_t));
        s_head = next(s_head);                            /* the ring is nearly empty by now */
        s_fill = 0;
    }
    s_recording = 0;
}

static void drain(void)
{
    static uint8_t draining;
    if (s_err & ERR_FLASH) return;
    if (s_recording) draining = 1;
    if (!draining || flash_busy()) return;
    if (s_next_page >= FLASH_PAGES) { s_err |= ERR_FULL; s_recording = draining = 0; return; }
    if (s_header_due) {
        flash_program_page(s_next_page++, (const uint8_t *)&s_head_page);
        s_header_due = 0;
    } else if (s_tail != s_head) {
        flash_program_page(s_next_page++, s_ring[s_tail].raw);
        s_tail = next(s_tail);
    } else if (!s_recording) {
        draining = 0;
    }
}

/* ---- reports ------------------------------------------------------------------------------------------------ */
static void put16(uint8_t *p, int32_t v)
{
    if (v > 32767) v = 32767;
    if (v < -32768) v = -32768;
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8);
}

static char *put_int(char *p, int32_t v)
{
    char t[11]; int n = 0;
    uint32_t u = v < 0 ? 0u - (uint32_t)v : (uint32_t)v;
    if (v < 0) *p++ = '-';
    do { t[n++] = (char)('0' + u % 10); u /= 10; } while (u);
    while (n) *p++ = t[--n];
    return p;
}

static float tilt_deg(void)
{
    float c = s_est.up[0] * s_est.up0[0] + s_est.up[1] * s_est.up0[1] + s_est.up[2] * s_est.up0[2];
    return acosf(c > 1 ? 1 : c < -1 ? -1 : c) / DEG;
}

static void telemetry(float acc_g, uint16_t vbat)
{
    uint8_t d[8];
    int32_t p = baro_pressure_pa();
    d[0] = (uint8_t)s_fl.state; d[1] = s_err;
    put16(d + 2, (int32_t)(s_est.h * 10)); put16(d + 4, (int32_t)(s_est.v * 10)); put16(d + 6, (int32_t)(acc_g * 100));
    hal_can_send(0x100, d);
    d[0] = (uint8_t)p; d[1] = (uint8_t)(p >> 8); d[2] = (uint8_t)(p >> 16); d[3] = (uint8_t)(tilt_deg());
    put16(d + 4, baro_temp_cdeg()); d[6] = (uint8_t)vbat; d[7] = (uint8_t)(vbat >> 8);
    hal_can_send(0x101, d);

    /* $FR1,state,errors,t_ms,height_dm,speed_dm_s,acc_cg,vbat_mv,next_page*XX */
    char b[80], *q = b;
    const int32_t f[] = { s_fl.state, s_err, (int32_t)hal_ms(), (int32_t)(s_est.h * 10), (int32_t)(s_est.v * 10),
                          (int32_t)(acc_g * 100), vbat, (int32_t)s_next_page };
    memcpy(q, "$FR1", 4); q += 4;
    for (unsigned i = 0; i < sizeof f / sizeof *f; i++) { *q++ = ','; q = put_int(q, f[i]); }
    uint8_t x = 0;
    for (char *c = b + 1; c < q; c++) x ^= (uint8_t)*c;
    *q++ = '*'; *q++ = "0123456789ABCDEF"[x >> 4]; *q++ = "0123456789ABCDEF"[x & 15]; *q++ = '\r'; *q++ = '\n';
    hal_serial_write((const uint8_t *)b, (size_t)(q - b));
}

/* Commands, one per line, accepted on the ground only:
 *   DUMP   sends "DATA <bytes>\n" and then the used flash as it is
 *   ERASE  erases the flash (up to a few minutes) and calibrates again */
static void command(const char *line)
{
    if (s_fl.state != FL_PAD && s_fl.state != FL_LANDED && s_fl.state != FL_CAL) return;
    if (s_recording || (s_err & ERR_FLASH)) return;
    if (!strcmp(line, "DUMP")) {
        uint8_t b[FLASH_PAGE];
        char *q = put_int((char *)memcpy(b, "DATA ", 5) + 5, (int32_t)(s_next_page * FLASH_PAGE));
        *q++ = '\n';
        while (flash_busy()) hal_watchdog();
        hal_serial_write(b, (size_t)(q - (char *)b));
        for (uint32_t p = 0; p < s_next_page; p++) {
            flash_read(p * FLASH_PAGE, b, sizeof b);
            hal_serial_write(b, sizeof b);
            hal_watchdog();
        }
    } else if (!strcmp(line, "ERASE")) {
        flash_erase_chip();
        while (flash_busy()) hal_watchdog();
        recorder_init();
    }
}

void recorder_idle(void)
{
    static char line[8];
    static uint8_t n;
    int c;
    drain();
    while ((c = hal_serial_getc()) >= 0) {
        if (c == '\n' || c == '\r') { line[n] = 0; if (n) command(line); n = 0; }
        else if (n < sizeof line - 1) line[n++] = (char)c;
        else n = 0;
    }
}

/* ---- one sample --------------------------------------------------------------------------------------------- */
static void calibrate(const float acc[3], const float gyr[3])
{
    float g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) / G0;
    float w = sqrtf(gyr[0] * gyr[0] + gyr[1] * gyr[1] + gyr[2] * gyr[2]) / DEG;
    if (g < 0.8f || g > 1.2f || w > 10.0f) { calibration_reset(); return; }    /* being handled: start over */
    for (int i = 0; i < 3; i++) { s_sum[i] += acc[i]; s_sum[3 + i] += gyr[i]; }
    if (++s_n < CAL_SAMPLES || !s_press_n) return;
    float a[3], b[3];
    for (int i = 0; i < 3; i++) { a[i] = s_sum[i] / s_n; b[i] = s_sum[3 + i] / s_n; }
    s_ref_pa = s_sum[6] / s_press_n;
    est_start(&s_est, a, b);
    flight_init(&s_fl);
}

void recorder_sample(void)
{
    imu_raw_t raw;
    float acc[3], gyr[3];
    uint32_t now = hal_ms(), dt_ms = now - s_last_ms;
    static uint16_t vbat;
    static uint8_t tick;
    if (s_err & (ERR_IMU | ERR_BARO)) return;
    s_last_ms = now;
    uint32_t us = hal_us();
    float dt = (float)(us - s_last_us) * 1e-6f;            /* the IMU clock is only good to a few percent */
    s_last_us = us;
    if (dt > 0.05f) dt = 0.05f;

    imu_read(&raw);
    int fresh = baro_service();
    for (int i = 0; i < 3; i++) {
        acc[i] = raw.acc[i] * (IMU_ACC_G_PER_LSB * G0);
        gyr[i] = raw.gyr[i] * (IMU_GYR_DPS_PER_LSB * DEG);
    }
    if (fresh && s_fl.state == FL_CAL) { s_sum[6] += (float)baro_pressure_pa(); s_press_n++; }
    if (s_fl.state == FL_CAL) { calibrate(acc, gyr); return; }

    float acc_g = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]) / G0;
    est_predict(&s_est, acc, gyr, dt);
    if (s_fl.state == FL_PAD) {                           /* a long wait must not let gyro or weather drift build up */
        est_pad_track(&s_est, acc, gyr, DT / 10.0f);
        if (fresh) s_ref_pa += ((float)baro_pressure_pa() - s_ref_pa) * (DT / 60.0f);
    }
    if (fresh) est_update_baro(&s_est, baro_altitude_m((float)baro_pressure_pa(), s_ref_pa));

    if (flight_step(&s_fl, acc_g, (s_est.acc_vertical + s_est.g_ref) / G0, s_est.h, s_est.v, dt_ms) && s_fl.state == FL_BOOST) start_recording();
    if (s_recording && s_fl.state == FL_LANDED && s_fl.since_ms > TAIL_MS) stop_recording();

    if (++tick >= TELEM_EVERY) {
        tick = 0;
        vbat = hal_vbat_mv();
        telemetry(acc_g, vbat);
        hal_leds(s_recording, s_err != 0);
    }
    log_rec_t r = { .type = 0xA5, .state = (uint8_t)s_fl.state, .seq = s_seq++, .t_ms = now,
                    .press_pa = baro_pressure_pa(), .temp_cdeg = baro_temp_cdeg(), .vbat_mv = vbat };
    float hd = s_est.h * 10.0f;
    r.h_dm = (int16_t)(hd > 32767 ? 32767 : hd < -32768 ? -32768 : hd);
    memcpy(r.acc, raw.acc, 6); memcpy(r.gyr, raw.gyr, 6);
    r.crc = crc16_ccitt(&r, 30);
    if (s_recording || s_fl.state == FL_PAD) ring_put(&r);
}
