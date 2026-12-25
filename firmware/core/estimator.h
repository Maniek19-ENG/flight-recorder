/* Height and vertical speed from accelerometer, gyroscope and barometer.
 *
 * On the pad the average accelerometer reading gives the "up" direction in board axes, so the board can be mounted
 * any way round. In flight the gyroscope keeps that direction up to date, the accelerometer is projected on it, and a
 * three-state Kalman filter (height, vertical speed, accelerometer bias) blends the result with the barometer. */
#ifndef ESTIMATOR_H
#define ESTIMATOR_H

typedef struct {
    float up[3];                         /* unit vector, board axes  */
    float gyro_bias[3];                  /* rad/s                    */
    float g_ref;                         /* what 1 g reads on the pad, m/s^2 */
    float h, v, b;                       /* m, m/s, m/s^2            */
    float P[3][3];
    float acc_vertical;                  /* last projected acceleration without gravity, m/s^2 */
    float up0[3];
} est_t;

/* acc in m/s^2 and gyr in rad/s, averaged on the pad */
void  est_start(est_t *e, const float acc[3], const float gyr[3]);
/* slow correction while the board stands on the pad: k is a small gain per sample */
void  est_pad_track(est_t *e, const float acc[3], const float gyr[3], float k);
void  est_predict(est_t *e, const float acc[3], const float gyr[3], float dt);
void  est_update_baro(est_t *e, float height_m);
#endif
