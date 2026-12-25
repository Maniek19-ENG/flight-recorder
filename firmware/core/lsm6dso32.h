/* LSM6DSO32: 3-axis accelerometer (+-32 g) and gyroscope (+-2000 dps) on SPI. */
#ifndef LSM6DSO32_H
#define LSM6DSO32_H
#include <stdint.h>

#define IMU_ACC_G_PER_LSB    0.000976f   /* datasheet, +-32 g range    */
#define IMU_GYR_DPS_PER_LSB  0.070f      /* datasheet, +-2000 dps range */
#define IMU_ODR_HZ           208

typedef struct { int16_t acc[3], gyr[3]; } imu_raw_t;

int  imu_init(void);                     /* 0 = ok, -1 = no answer, -2 = a register did not take its value */
void imu_read(imu_raw_t *out);
#endif
