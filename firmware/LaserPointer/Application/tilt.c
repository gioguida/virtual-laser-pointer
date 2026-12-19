/*
 * tilt.c -- Algorithm A: accelerometer-only tilt estimator with EMA smoothing.
 *
 * Computes roll and pitch directly from the measured gravity vector using
 * four-quadrant atan2f(), then applies a first-order exponential moving average
 * (EMA) to suppress MEMS noise and small hand tremors.
 *
 * On the first sample after tilt_init(), the filter seeds directly to the
 * measured angle rather than starting at 0 deg so the pointer does not glide in
 * from the center on startup or after waking from Stop 2.
 *
 * Uses strictly 32-bit float math (atan2f, sqrtf, f-suffixed literals) so the
 * Cortex-M4F hardware FPU handles every operation without software doubles.
 */

#include "tilt.h"
#include <math.h>

/*
 * Initialize the tilt estimator with EMA factor beta = dt / (tau + dt).
 * Clears the started flag so the next sample snaps immediately to the board's
 * actual orientation.
 */
void tilt_init(tilt_t *t, float beta) {
    t->beta    = beta;
    t->roll    = 0.0f;
    t->pitch   = 0.0f;
    t->started = false;
}

/*
 * Update roll and pitch from the latest sample's accelerometer reading.
 * Uses sqrtf(ay^2 + az^2) in the pitch denominator so roll does not distort
 * pitch. Yaw is physically unobservable from gravity alone and is output as 0.
 */
void tilt_step(tilt_t *t, const sample_t *s, angles_t *out) {
    float ay = s->a_g[1];
    float az = s->a_g[2];
    float roll_acc  = atan2f(ay, az) * RAD2DEG;
    float pitch_acc = atan2f(-s->a_g[0], sqrtf(ay * ay + az * az)) * RAD2DEG;

    if (!t->started) {
        t->roll    = roll_acc;
        t->pitch   = pitch_acc;
        t->started = true;
    } else {
        t->roll  += t->beta * (roll_acc  - t->roll);
        t->pitch += t->beta * (pitch_acc - t->pitch);
    }

    out->roll_deg  = t->roll;
    out->pitch_deg = t->pitch;
    out->yaw_deg   = 0.0f;
}
