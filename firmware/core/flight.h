/* Flight phase detection. It only labels the log and starts / stops recording: nothing on this board is fired by it. */
#ifndef FLIGHT_H
#define FLIGHT_H
#include <stdint.h>
typedef enum { FL_CAL, FL_PAD, FL_BOOST, FL_COAST, FL_DESCENT, FL_LANDED } flight_state_t;

typedef struct {
    flight_state_t state;
    uint32_t since_ms, hold_ms;          /* time in this state; how long the exit condition has held */
    float max_h, still_h;                /* highest point; height where it last stopped moving */
} flight_t;

void flight_init(flight_t *f);
/* acc_g: length of the accelerometer vector; acc_up_g: its part along "up" (both in g, 1 at rest).
 * Returns 1 when the state changed. */
int  flight_step(flight_t *f, float acc_g, float acc_up_g, float h, float v, uint32_t dt_ms);
#endif
