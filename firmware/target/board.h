/* FR-1 pin map. Same as hardware/source/netlist.py. */
#ifndef BOARD_H
#define BOARD_H
#include "stm32f0xx.h"
#define PIN(n)        (1u << (n))
#define IMU_CS_PORT   GPIOA
#define IMU_CS_PIN    4
#define BARO_CS_PORT  GPIOB
#define BARO_CS_PIN   0
#define FLASH_CS_PORT GPIOB
#define FLASH_CS_PIN  12
#define IMU_INT_PORT  GPIOB
#define IMU_INT_PIN   1
#define LED_PORT      GPIOB
#define LED_REC_PIN   3
#define LED_ERR_PIN   4
#define RS485_BAUD    460800u
void board_init(void);
int  board_imu_ready(void);
#endif
