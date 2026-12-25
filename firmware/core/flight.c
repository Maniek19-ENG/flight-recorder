#include "flight.h"
#include <math.h>

void flight_init(flight_t *f) { *f = (flight_t){ .state = FL_PAD }; }

int flight_step(flight_t *f, float acc_g, float acc_up_g, float h, float v, uint32_t dt_ms)
{
    int cond = 0;
    uint32_t need = 0;
    f->since_ms += dt_ms;
    if (f->state >= FL_BOOST && h > f->max_h) f->max_h = h;

    switch (f->state) {
    case FL_PAD:     cond = acc_g > 3.0f;                 need = 60;   break;   /* knocks are shorter */
    case FL_BOOST:   cond = acc_up_g < 0.0f;              need = 60;   break;   /* drag points down: thrust is gone */
    case FL_COAST:   cond = v < 0.0f && f->max_h - h > 0.5f; need = 50; break;
    case FL_DESCENT:                                      /* height only: the attitude is unreliable after touchdown */
        cond = fabsf(h - f->still_h) < 2.5f;
        if (!cond) f->still_h = h;
        need = 5000;
        break;
    default: return 0;
    }
    f->hold_ms = cond ? f->hold_ms + dt_ms : 0;
    if (f->hold_ms < need || !cond) return 0;
    f->state = (flight_state_t)(f->state + 1);
    f->since_ms = f->hold_ms = 0;
    return 1;
}
