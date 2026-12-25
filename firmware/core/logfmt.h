/* Flash layout: one header page, then pages of eight 32-byte records. Little endian. */
#ifndef LOGFMT_H
#define LOGFMT_H
#include <stdint.h>
#define LOG_MAGIC   0x31524C46u          /* "FLR1" */
#define LOG_VERSION 1

typedef struct {
    uint8_t  type;                       /* 0xA5 */
    uint8_t  state;                      /* flight_state_t */
    uint16_t seq;
    uint32_t t_ms;
    int16_t  acc[3], gyr[3];             /* raw counts */
    int32_t  press_pa;
    int16_t  temp_cdeg;
    int16_t  h_dm;                       /* filter output, 0.1 m */
    uint16_t vbat_mv;
    uint16_t crc;                        /* CRC-16 of the 30 bytes before it */
} log_rec_t;
_Static_assert(sizeof(log_rec_t) == 32, "record must stay 32 bytes");

typedef struct {
    uint32_t magic;
    uint16_t version, flight_no;         /* flight_no counts from power-up */
    uint32_t start_ms;
    float    ref_pa, g_ref, up[3], gyro_bias[3];
    float    acc_g_per_lsb, gyr_dps_per_lsb;
    uint16_t baro_prom[8];
    uint8_t  pad[256 - 12 - 40 - 16 - 2];
    uint16_t crc;
} log_head_t;
_Static_assert(sizeof(log_head_t) == 256, "header must fill one page");
#endif
