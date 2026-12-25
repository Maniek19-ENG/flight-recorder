/* MS5611-01BA03 barometer on SPI. One conversion at a time, never waits: call baro_service() once per sample. */
#ifndef MS5611_H
#define MS5611_H
#include <stdint.h>

typedef struct { uint16_t c[8]; } baro_prom_t;

int  baro_init(void);                    /* 0 = ok, -1 = no answer, -2 = PROM checksum wrong */
int  baro_service(void);                 /* 1 when a new pressure is ready */
int32_t baro_pressure_pa(void);
int16_t baro_temp_cdeg(void);
const baro_prom_t *baro_prom(void);

/* exposed for the tests */
uint8_t baro_crc4(const uint16_t prom[8]);
void    baro_compensate(const baro_prom_t *p, uint32_t d1, uint32_t d2, int32_t *press_pa, int16_t *temp_cdeg);
float   baro_altitude_m(float press_pa, float ref_pa);
#endif
