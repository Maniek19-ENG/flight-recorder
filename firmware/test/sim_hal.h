#ifndef SIM_HAL_H
#define SIM_HAL_H
#include <stdint.h>
/* what the simulated sensors should show right now */
typedef struct { double acc_g[3], gyr_dps[3], press_pa, temp_c; } sim_input_t;
extern sim_input_t sim_in;
extern double   sim_time_ms;
extern uint8_t *sim_flash;               /* 16 MB */
extern int      sim_flash_faults;        /* programming a bit from 0 to 1, writing while busy, ... */
extern int      sim_can_frames, sim_serial_lines;
extern uint8_t  sim_can_last[2][8];
extern int      sim_imu_dead, sim_prom_bad;
void sim_reset(int erase_flash);
void sim_serial_send(const char *s);
void sim_serial_capture(uint8_t *buf, uint32_t cap);
extern uint32_t sim_captured;
#endif
