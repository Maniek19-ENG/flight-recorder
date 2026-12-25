#include "lsm6dso32.h"
#include "hal.h"

#define REG_INT1_CTRL 0x0D
#define REG_WHO_AM_I  0x0F
#define REG_CTRL1_XL  0x10
#define REG_CTRL2_G   0x11
#define REG_CTRL3_C   0x12
#define REG_CTRL4_C   0x13
#define REG_OUTX_L_G  0x22
#define READ_FLAG     0x80

static uint8_t reg_read(uint8_t reg)
{
    uint8_t h = reg | READ_FLAG, v = 0;
    hal_spi(DEV_IMU, &h, 1, NULL, &v, 1);
    return v;
}

static int reg_write(uint8_t reg, uint8_t val)
{
    hal_spi(DEV_IMU, &reg, 1, &val, NULL, 1);
    return reg_read(reg) == val ? 0 : -2;
}

int imu_init(void)
{
    if (reg_read(REG_WHO_AM_I) != 0x6C)
        return -1;
    uint8_t reg = REG_CTRL3_C, reset = 0x01;              /* SW_RESET clears itself */
    hal_spi(DEV_IMU, &reg, 1, &reset, NULL, 1);
    hal_delay_ms(10);
    int e = 0;
    e |= reg_write(REG_CTRL3_C, 0x44);                    /* BDU, address auto-increment */
    e |= reg_write(REG_CTRL4_C, 0x04);                    /* I2C off, SPI only           */
    e |= reg_write(REG_CTRL1_XL, 0x54);                   /* 208 Hz, FS = 01 = +-32 g    */
    e |= reg_write(REG_CTRL2_G, 0x5C);                    /* 208 Hz, FS = 11 = +-2000 dps */
    e |= reg_write(REG_INT1_CTRL, 0x01);                  /* accelerometer data ready on INT1 */
    return e ? -2 : 0;
}

void imu_read(imu_raw_t *out)
{
    uint8_t h = REG_OUTX_L_G | READ_FLAG, b[12];
    hal_spi(DEV_IMU, &h, 1, NULL, b, sizeof b);
    for (int i = 0; i < 3; i++) {
        out->gyr[i] = (int16_t)(b[2 * i] | b[2 * i + 1] << 8);
        out->acc[i] = (int16_t)(b[6 + 2 * i] | b[7 + 2 * i] << 8);
    }
}
