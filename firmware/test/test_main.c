#include "crc.h"
#include "flight_sim.h"
#include "hal.h"
#include "logfmt.h"
#include "lsm6dso32.h"
#include "ms5611.h"
#include "recorder.h"
#include "sim_hal.h"
#include "w25q128.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

static int s_checks, s_failed;
#define CHECK(c) do { s_checks++; if (!(c)) { s_failed++; printf("  FAILED %s:%d  %s\n", __FILE__, __LINE__, #c); } } while (0)
#define NEAR(a, b, tol) CHECK(fabs((double)(a) - (double)(b)) <= (tol))

static void test_crc(void)
{
    CHECK(crc16_ccitt("123456789", 9) == 0x29B1);                       /* published check value */
    const uint16_t an520[8] = { 0x3132, 0x3334, 0x3536, 0x3738, 0x3940, 0x4142, 0x4344, 0x4500 };
    CHECK(baro_crc4(an520) == 0x0B);                                    /* example in TE AN520 */
}

static void test_baro_math(void)
{
    baro_prom_t p = { { 0, 40127, 36924, 23317, 23282, 33464, 28312, 0 } };
    int32_t pa; int16_t t;
    baro_compensate(&p, 9085466, 8569150, &pa, &t);                     /* worked example in the datasheet */
    CHECK(pa == 100009 && t == 2007);
    baro_compensate(&p, 9085466, 8569150 - 1500000, &pa, &t);           /* cold branch must run and stay finite */
    CHECK(t < -1500 && pa > 30000 && pa < 130000);
    NEAR(baro_altitude_m(101325, 101325), 0, 0.001);
    NEAR(baro_altitude_m(89874.6f, 101325), 1000, 2);                   /* ISA pressure at 1000 m */
}

static void test_drivers(void)
{
    imu_raw_t r;
    sim_reset(1);
    CHECK(imu_init() == 0);
    sim_in.acc_g[0] = 25; sim_in.acc_g[2] = -1; sim_in.gyr_dps[1] = 1500;
    imu_read(&r);
    NEAR(r.acc[0] * IMU_ACC_G_PER_LSB, 25, 0.01); NEAR(r.acc[2] * IMU_ACC_G_PER_LSB, -1, 0.01);
    NEAR(r.gyr[1] * IMU_GYR_DPS_PER_LSB, 1500, 0.1);
    sim_imu_dead = 1; CHECK(imu_init() == -1); sim_imu_dead = 0;

    CHECK(baro_init() == 0);
    CHECK(baro_service() == 0);                                         /* conversion not finished: no sample */
    sim_time_ms += 5; baro_service(); sim_time_ms += 5; baro_service(); sim_time_ms += 5;
    int ok = 0;
    for (int i = 0; i < 10; i++) { ok |= baro_service(); sim_time_ms += 5; }
    CHECK(ok); NEAR(baro_pressure_pa(), 101325, 2); NEAR(baro_temp_cdeg(), 2100, 2);
    sim_prom_bad = 1; CHECK(baro_init() == -2); sim_prom_bad = 0;
}

static void test_flash(void)
{
    uint8_t w[256], r[256];
    sim_reset(1);
    CHECK(flash_init() == 0 && flash_first_free_page() == 0);
    for (int i = 0; i < 256; i++) w[i] = (uint8_t)(i * 7);
    for (unsigned p = 0; p < 300; p++) { while (flash_busy()) {} flash_program_page(p, w); }
    while (flash_busy()) {}
    flash_read(299 * 256, r, 256);
    CHECK(!memcmp(w, r, 256) && flash_first_free_page() == 300 && sim_flash_faults == 0);
    memset(sim_flash, 0, 1u << 24);
    CHECK(flash_first_free_page() == FLASH_PAGES);
}

typedef struct { int records, bad, gaps, first_state, last_state; uint32_t t_first, t_boost; } log_check_t;

static log_check_t check_log(uint32_t page, uint32_t end)
{
    log_check_t c = { .first_state = -1 };
    int seq = -1;
    for (; page < end; page++) for (int i = 0; i < 8; i++) {
        log_rec_t r;
        memcpy(&r, sim_flash + page * 256 + i * 32, 32);
        if (r.type == 0xFF) continue;
        if (r.type != 0xA5 || crc16_ccitt(&r, 30) != r.crc) { c.bad++; continue; }
        if (seq >= 0 && r.seq != (uint16_t)(seq + 1)) c.gaps++;
        seq = r.seq;
        if (c.first_state < 0) { c.first_state = r.state; c.t_first = r.t_ms; }
        if (r.state == FL_BOOST && !c.t_boost) c.t_boost = r.t_ms;
        c.last_state = r.state;
        c.records++;
    }
    return c;
}

static void test_flights(void)
{
    double worst_apo = 0, worst_v = 0, worst_lag = 0;
    for (unsigned seed = 1; seed <= 30; seed++) {
        truth_t t; result_t r; log_head_t h;
        sim_reset(1);
        fly(seed, (int)(seed % 3), 6.0, &t, &r, NULL);
        CHECK(recorder_errors() == 0 && sim_flash_faults == 0);
        CHECK(recorder_flight()->state == FL_LANDED);
        CHECK(r.t_state[FL_BOOST] - t.t_launch < 0.15);
        CHECK(fabs(r.t_state[FL_COAST] - t.t_burnout) < 0.2);
        double lag = r.t_state[FL_DESCENT] - t.t_apogee;
        CHECK(lag > -0.3 && lag < 1.0);
        CHECK(r.t_state[FL_LANDED] > t.t_land);
        NEAR(r.apogee_m, t.apogee_m, 3.0);
        CHECK(r.err_h_rms < 2.0 && r.err_v_rms < 2.0);
        if (fabs(r.apogee_m - t.apogee_m) > worst_apo) worst_apo = fabs(r.apogee_m - t.apogee_m);
        if (r.err_v_rms > worst_v) worst_v = r.err_v_rms;
        if (fabs(lag) > worst_lag) worst_lag = fabs(lag);
        memcpy(&h, sim_flash, 256);
        CHECK(h.magic == LOG_MAGIC && crc16_ccitt(&h, 254) == h.crc);
        log_check_t c = check_log(1, recorder_next_page());
        CHECK(c.bad == 0 && c.gaps == 0 && c.first_state == FL_PAD && c.last_state == FL_LANDED);
        CHECK(c.t_boost - c.t_first > 700);                             /* history from before the launch */
    }
    printf("  30 flights: apogee error <= %.2f m, speed error <= %.2f m/s rms, apogee detected within %.2f s\n",
           worst_apo, worst_v, worst_lag);
}

static void test_no_false_launch(void)
{
    sim_reset(1);
    recorder_init();
    for (int k = 0; k < 208 * 60; k++) {
        double t = k / 208.0;
        sim_time_ms += 1000.0 / 208;
        double knock = (t > 10 && fmod(t, 3) < 0.03) ? 8 : 0;            /* 30 ms knocks of 8 g */
        double wind = 0.15 * sin(3 * t);
        sim_in.acc_g[0] = 1 + knock; sim_in.acc_g[1] = wind;
        sim_in.press_pa = 101325 + 40 * sin(t / 5);                     /* gusts: +-3 m */
        recorder_sample(); recorder_idle();
    }
    CHECK(recorder_flight()->state == FL_PAD);
    CHECK(recorder_next_page() == 0);
}

static void test_second_flight_and_dump(void)
{
    truth_t t; result_t r;
    sim_reset(1);
    fly(5, 0, 5, &t, &r, NULL);
    uint32_t first = recorder_next_page();
    log_check_t a = check_log(1, first);
    double keep = sim_time_ms;
    sim_reset(0); sim_time_ms = keep;
    fly(6, 1, 5, &t, &r, NULL);                                         /* power cycle, no erase */
    CHECK(recorder_next_page() > first && sim_flash_faults == 0);
    log_check_t b = check_log(first + 1, recorder_next_page());
    CHECK(check_log(1, first).records == a.records && b.bad == 0 && b.gaps == 0);

    uint32_t size = recorder_next_page() * 256;
    uint8_t *buf = malloc(size + 64);
    sim_serial_capture(buf, size + 64);
    sim_serial_send("dump\nDUMPX\nDUMP\n");                             /* only the exact word counts */
    recorder_idle();
    char head[32]; snprintf(head, sizeof head, "DATA %u\n", size);
    CHECK(sim_captured == size + strlen(head) && !memcmp(buf, head, strlen(head)) &&
          !memcmp(buf + strlen(head), sim_flash, size));
    free(buf);
    sim_serial_send("ERASE\n");
    recorder_idle();
    CHECK(recorder_next_page() == 0 && sim_flash[0] == 0xFF);
}

static void test_faults(void)
{
    truth_t t; result_t r;
    sim_reset(1); sim_imu_dead = 1; recorder_init();
    CHECK(recorder_errors() & ERR_IMU);
    sim_reset(1); sim_prom_bad = 1; recorder_init();
    CHECK(recorder_errors() & ERR_BARO);

    sim_reset(1);                                                       /* flash fills up in flight */
    memset(sim_flash, 0, (FLASH_PAGES - 50) * 256u);
    fly(3, 2, 5, &t, &r, NULL);
    CHECK((recorder_errors() & ERR_FULL) && sim_flash_faults == 0 && recorder_next_page() == FLASH_PAGES);
    CHECK(check_log(FLASH_PAGES - 49, FLASH_PAGES).bad == 0);
    CHECK(recorder_flight()->state == FL_LANDED);                       /* telemetry went on */
    CHECK(sim_can_frames > 100 && sim_can_last[0][0] == FL_LANDED);
}

int main(int argc, char **argv)
{
    if (argc == 4 && !strcmp(argv[1], "sim")) {                         /* sim <truth.csv> <flash.bin> */
        truth_t t; result_t r;
        FILE *f = fopen(argv[2], "w");
        sim_reset(1);
        fly(7, 0, 6, &t, &r, f); fclose(f);
        f = fopen(argv[3], "wb"); fwrite(sim_flash, 256, recorder_next_page(), f); fclose(f);
        printf("true apogee %.1f m, recorded %.1f m, max speed %.1f m/s, max %.1f g, height error %.2f m rms, %u pages\n",
               t.apogee_m, r.apogee_m, t.max_v, t.max_acc_g, r.err_h_rms, recorder_next_page());
        return 0;
    }
    struct { const char *name; void (*fn)(void); } tests[] = {
        { "checksums", test_crc }, { "barometer math", test_baro_math }, { "sensor drivers", test_drivers },
        { "flash driver", test_flash }, { "simulated flights", test_flights }, { "no false launch", test_no_false_launch },
        { "second flight, dump, erase", test_second_flight_and_dump }, { "faults", test_faults } };
    for (unsigned i = 0; i < sizeof tests / sizeof *tests; i++) {
        int before = s_failed;
        tests[i].fn();
        printf("%-28s %s\n", tests[i].name, s_failed == before ? "ok" : "FAILED");
    }
    printf("%d checks, %d failed\n", s_checks, s_failed);
    return s_failed != 0;
}
