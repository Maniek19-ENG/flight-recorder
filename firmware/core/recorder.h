#ifndef RECORDER_H
#define RECORDER_H
#include <stdint.h>
#include "estimator.h"
#include "flight.h"

enum { ERR_IMU = 1, ERR_BARO = 2, ERR_FLASH = 4, ERR_FULL = 8, ERR_OVERRUN = 16 };

void recorder_init(void);
void recorder_sample(void);              /* call once per IMU data-ready */
void recorder_idle(void);                /* call as often as possible    */

const est_t    *recorder_est(void);
const flight_t *recorder_flight(void);
uint8_t         recorder_errors(void);
uint32_t        recorder_next_page(void);
#endif
