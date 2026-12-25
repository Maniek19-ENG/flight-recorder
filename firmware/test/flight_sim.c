/* flight_sim.c - a small model rocket, simulated with thrust, drag, a slow pitch-over, roll and a parachute.
 * Sensor noise, bias, rounding and clipping are added before the data reaches the simulated chips. */
#include "flight_sim.h"
#include "lsm6dso32.h"
#include "recorder.h"
#include "sim_hal.h"
#include <math.h>
#include <string.h>

static unsigned s_seed;
static double uniform(void) { s_seed = s_seed * 1664525u + 1013904223u; return ((s_seed >> 8) + 0.5) / 16777216.0; }
static double gauss(double s) { return s * sqrt(-2 * log(uniform())) * cos(6.283185307 * uniform()); }

void fly(unsigned seed, int axis, double pad_s, truth_t *t, result_t *r, FILE *csv)
{
    const double g = 9.80665, m = 0.60, burn = 1.6, thrust = 62.0, rho = 1.2, cda = 0.45 * 0.0024,
                 dt = 1.0 / (208 * (1 + 0.015 * ((int)(seed % 5) - 2)));    /* IMU clock up to 3 % off */
    double h = 0, v = 0, x = 0, vx = 0, th = 0, roll = 0, chute = 0, n = 0, se = 0, sv = 0;
    double ba[3], bg[3];
    int landed = 0, last = -1;
    s_seed = seed * 2654435761u + 1;
    for (int i = 0; i < 3; i++) { ba[i] = gauss(0.02); bg[i] = gauss(0.5); }
    memset(t, 0, sizeof *t); memset(r, 0, sizeof *r);
    recorder_init();
    double t0 = sim_time_ms / 1000, launch = t0 + pad_s;
    if (csv) fprintf(csv, "t_s,true_h,true_v,true_acc_g,est_h,est_v,state\n");

    for (long k = 1;; k++) {
        double now = t0 + k * dt, tf = now - launch;
        double T = tf > 0 && tf < burn ? thrust * (tf < 0.3 ? 1.5 : 0.92) : 0;
        double speed = hypot(v, vx), sf_axial, wpitch = 0, wroll = 0, side = 0;
        if (tf <= 0) {
            sf_axial = g;
        } else if (landed) {                              /* odd seeds: knocked over faster than the gyro can follow */
            sf_axial = seed & 1 ? 0 : g * cos(th); side = seed & 1 ? g : -g * sin(th);
        } else {
            if (!t->t_launch) t->t_launch = now;
            if (!chute && tf > 0.3) wpitch = 0.012 + 0.10 * (tf > 4 ? 1 : tf / 4);   /* gravity turn, rad/s */
            wroll = chute ? 0.5 * sin(tf) : 2.5;                                    /* rad/s */
            if (chute) wpitch = 0.6 * cos(2.0 * tf);
            double D = 0.5 * rho * (chute ? 0.32 : cda) * speed * speed;
            double ax = (T * sin(th) - (speed > 0.01 ? D * vx / speed : 0)) / m;
            double az = (T * cos(th) - (speed > 0.01 ? D * v / speed : 0)) / m - g;
            sf_axial = ax * sin(th) + (az + g) * cos(th);
            side = ax * cos(th) - (az + g) * sin(th);
            v += az * dt; vx += ax * dt; h += v * dt; x += vx * dt;
            th += wpitch * dt; roll += wroll * dt;
            double total = hypot(ax, az + g) / g;
            if (total > t->max_acc_g) t->max_acc_g = total;
            if (v > t->max_v) t->max_v = v;
            if (h > t->apogee_m) t->apogee_m = h;
            if (!t->t_burnout && tf >= burn) t->t_burnout = now;
            if (!t->t_apogee && v < 0) t->t_apogee = now;
            if (!chute && t->t_apogee && now > t->t_apogee + 1.0) chute = 1;
            if (h <= 0 && tf > 1) { landed = 1; t->t_land = now; h = v = vx = 0; }
        }
        /* body frame: axis = the direction that points up on the pad, b1 / b2 across it */
        double vib = T > 0 ? 0.8 : 0.0, f[3], w[3];
        int b1 = (axis + 1) % 3, b2 = (axis + 2) % 3;
        f[axis] = sf_axial / g; f[b1] = side / g * cos(roll); f[b2] = -side / g * sin(roll);
        w[axis] = wroll; w[b1] = wpitch * sin(roll); w[b2] = wpitch * cos(roll);
        for (int i = 0; i < 3; i++) {
            sim_in.acc_g[i] = f[i] + ba[i] + gauss(0.01 + vib);
            sim_in.gyr_dps[i] = w[i] * 57.29578 + bg[i] + gauss(0.15);
        }
        sim_in.press_pa = 101325 * pow(1 - h / 44330, 5.2549) + gauss(2.7);
        sim_in.temp_c = 24 - 0.0065 * h;

        if (sim_time_ms < now * 1000) sim_time_ms = now * 1000;
        recorder_sample();
        for (int i = 0; i < 6; i++) { recorder_idle(); sim_time_ms += 0.2; }

        const est_t *e = recorder_est();
        int st = recorder_flight()->state;
        if (st != last && st >= 0 && st < 6) { r->t_state[st] = now; last = st; }
        if (st >= FL_BOOST) {
            double eh = (double)e->h - h, ev = (double)e->v - v;
            if (st < FL_LANDED) { se += eh * eh; sv += ev * ev; n++; if (fabs(eh) > r->err_h_max) r->err_h_max = fabs(eh); }
        }
        if (csv && tf > -1) fprintf(csv, "%.4f,%.3f,%.3f,%.3f,%.3f,%.3f,%d\n", tf, h, v, sqrt(f[0]*f[0]+f[1]*f[1]+f[2]*f[2]), (double)e->h, (double)e->v, st);
        if ((landed && now > t->t_land + 20) || tf > 300) { t->end_s = tf; break; }
    }
    r->err_h_rms = sqrt(se / (n ? n : 1)); r->err_v_rms = sqrt(sv / (n ? n : 1));
    r->apogee_m = recorder_flight()->max_h;
}
