#ifndef FLIGHT_SIM_H
#define FLIGHT_SIM_H
#include <stdio.h>
typedef struct { double apogee_m, max_v, max_acc_g, t_launch, t_burnout, t_apogee, t_land; double end_s; } truth_t;
typedef struct { double err_h_rms, err_h_max, err_v_rms, apogee_m; double t_state[6]; } result_t;
/* flies one simulated rocket flight through the firmware; csv may be NULL */
void fly(unsigned seed, int axis, double pad_s, truth_t *t, result_t *r, FILE *csv);
#endif
