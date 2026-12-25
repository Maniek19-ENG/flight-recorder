#include "estimator.h"
#include <math.h>
#include <string.h>

#define SIGMA_VEL   1.5f                 /* m/s per sqrt(s): sensor noise plus attitude error */
#define SIGMA_BIAS  0.05f                /* m/s^2 per sqrt(s) */
#define SIGMA_BARO  0.6f                 /* m */

static float dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

void est_start(est_t *e, const float acc[3], const float gyr[3])
{
    memset(e, 0, sizeof *e);
    e->g_ref = sqrtf(dot(acc, acc));
    for (int i = 0; i < 3; i++) {
        e->up[i] = e->up0[i] = acc[i] / e->g_ref;
        e->gyro_bias[i] = gyr[i];
    }
    e->P[0][0] = 1.0f; e->P[1][1] = 0.1f; e->P[2][2] = 0.05f;
}

void est_pad_track(est_t *e, const float acc[3], const float gyr[3], float k)
{
    float len = sqrtf(dot(acc, acc));
    if (fabsf(len - e->g_ref) > 0.1f * e->g_ref) return;  /* bumped, or already lifting off */
    for (int i = 0; i < 3; i++) {
        e->up[i] += k * (acc[i] / len - e->up[i]);
        e->up0[i] = e->up[i];
        e->gyro_bias[i] += k * (gyr[i] - e->gyro_bias[i]);
    }
}

void est_predict(est_t *e, const float acc[3], const float gyr[3], float dt)
{
    /* a direction fixed in the world turns with -w in board axes; second-order step, then renormalise */
    float w[3], d1[3], d2[3];
    for (int i = 0; i < 3; i++) w[i] = (gyr[i] - e->gyro_bias[i]) * dt;
    d1[0] = e->up[1] * w[2] - e->up[2] * w[1];
    d1[1] = e->up[2] * w[0] - e->up[0] * w[2];
    d1[2] = e->up[0] * w[1] - e->up[1] * w[0];
    d2[0] = d1[1] * w[2] - d1[2] * w[1];
    d2[1] = d1[2] * w[0] - d1[0] * w[2];
    d2[2] = d1[0] * w[1] - d1[1] * w[0];
    for (int i = 0; i < 3; i++) e->up[i] += d1[i] + 0.5f * d2[i];
    float n = 1.0f / sqrtf(dot(e->up, e->up));
    for (int i = 0; i < 3; i++) e->up[i] *= n;

    e->acc_vertical = dot(acc, e->up) - e->g_ref;
    float a = e->acc_vertical - e->b;
    e->h += e->v * dt + 0.5f * a * dt * dt;
    e->v += a * dt;

    /* P = F P F' + Q with F = [1 dt -dt^2/2; 0 1 -dt; 0 0 1] */
    float F[3][3] = { { 1, dt, -0.5f * dt * dt }, { 0, 1, -dt }, { 0, 0, 1 } }, T[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            T[i][j] = F[i][0] * e->P[0][j] + F[i][1] * e->P[1][j] + F[i][2] * e->P[2][j];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            e->P[i][j] = T[i][0] * F[j][0] + T[i][1] * F[j][1] + T[i][2] * F[j][2];
    e->P[1][1] += SIGMA_VEL * SIGMA_VEL * dt;
    e->P[2][2] += SIGMA_BIAS * SIGMA_BIAS * dt;
}

void est_update_baro(est_t *e, float height_m)
{
    float s = e->P[0][0] + SIGMA_BARO * SIGMA_BARO;
    float k[3] = { e->P[0][0] / s, e->P[1][0] / s, e->P[2][0] / s };
    float r = height_m - e->h, p0[3] = { e->P[0][0], e->P[0][1], e->P[0][2] };
    e->h += k[0] * r; e->v += k[1] * r; e->b += k[2] * r;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            e->P[i][j] -= k[i] * p0[j];
}
