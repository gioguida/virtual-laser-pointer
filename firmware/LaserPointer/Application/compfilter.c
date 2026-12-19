/*
 * compfilter.c -- Algorithm B: complementary filter with gyroscope yaw.
 *
 * Fuses high-frequency gyroscope integration with low-frequency accelerometer
 * tilt for roll and pitch:
 *     angle = alpha * (angle + gyro * dt) + (1 - alpha) * angle_acc
 *
 * Because alpha (~0.98) weights the gyro heavily on each step, short linear
 * accelerations (like sliding the board sideways) barely disturb the angle,
 * while the small (1 - alpha) accelerometer term continuously pulls roll and
 * pitch back toward gravity so gyro drift cannot accumulate on those two axes.
 *
 * Yaw has no gravity reference without a magnetometer, so it is integrated
 * directly from gyro Z (after bias subtraction) and zeroed via the recenter
 * button. All arithmetic uses 32-bit float for the Cortex-M4F hardware FPU.
 */

#include "compfilter.h"
#include <math.h>

/*
 * Helper to compute instantaneous roll and pitch [deg] from the accelerometer
 * vector using the same sensor-frame convention as Algorithm A.
 */
static void accel_angles(const sample_t *s, float *roll_deg, float *pitch_deg) {
    float ay = s->a_g[1];
    float az = s->a_g[2];
    *roll_deg  = atan2f(ay, az) * RAD2DEG;
    *pitch_deg = atan2f(-s->a_g[0], sqrtf(ay * ay + az * az)) * RAD2DEG;
}

/*
 * Initialize filter parameters and clear the state so the next sample snaps
 * roll and pitch to the accelerometer immediately instead of ramping from 0.
 */
void cf_init(cf_t *f, float alpha, float dt) {
    f->alpha   = alpha;
    f->dt      = dt;
    f->roll    = 0.0f;
    f->pitch   = 0.0f;
    f->yaw     = 0.0f;
    f->started = false;
}

/*
 * Anchor roll and pitch immediately to the current accelerometer measurement
 * and reset yaw to 0 deg. Used right after waking from Stop 2 so the pointer
 * starts cleanly from the board's new hand-held pose.
 */
void cf_reset_from_accel(cf_t *f, const sample_t *s) {
    accel_angles(s, &f->roll, &f->pitch);
    f->yaw     = 0.0f;
    f->started = true;
}

/*
 * Execute one complementary filter step.
 * On the first call after cf_init(), seeds roll/pitch from gravity and zeroes
 * yaw. On subsequent calls, predicts roll/pitch from the gyro, blends in the
 * accelerometer tilt, and integrates gyro Z for yaw.
 */
void cf_step(cf_t *f, const sample_t *s, angles_t *out) {
    float roll_acc, pitch_acc;
    accel_angles(s, &roll_acc, &pitch_acc);

    if (!f->started) {
        f->roll    = roll_acc;
        f->pitch   = pitch_acc;
        f->yaw     = 0.0f;
        f->started = true;
    } else {
        float a = f->alpha;
        f->roll  = a * (f->roll  + s->g_dps[0] * f->dt) + (1.0f - a) * roll_acc;
        f->pitch = a * (f->pitch + s->g_dps[1] * f->dt) + (1.0f - a) * pitch_acc;
        f->yaw  += s->g_dps[2] * f->dt;
    }

    out->roll_deg  = f->roll;
    out->pitch_deg = f->pitch;
    out->yaw_deg   = f->yaw;
}
