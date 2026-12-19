/*
 * calib.c -- Gyroscope bias estimation using Welford's online algorithm.
 *
 * Computes the 3-axis mean and unbiased sample variance in a single pass with
 * constant RAM (no sample buffer required). Welford's recurrence subtracts the
 * running mean before squaring, avoiding the catastrophic cancellation that
 * plagues the naive (sum(x^2) - sum(x)^2/n) formula in 32-bit float.
 *
 * Once the target sample count is reached, the standard deviation of every
 * axis is checked against max_std to ensure the board was genuinely still.
 */

#include "calib.h"
#include <math.h>
#include <stddef.h>

/*
 * Start a fresh calibration run expecting n_samples consecutive readings and
 * rejecting the result if any axis's standard deviation exceeds max_std_dps.
 */
void calib_start(calib_t *c, uint32_t n_samples, float max_std_dps) {
    c->n       = 0u;
    c->target  = n_samples;
    c->max_std = max_std_dps;
    for (int i = 0; i < 3; i++) {
        c->mean[i] = 0.0f;
        c->m2[i]   = 0.0f;
    }
}

/*
 * Incorporate one raw gyroscope sample [dps] (with NO previous bias subtracted)
 * via Welford's update. Returns CALIB_BUSY until target samples are collected,
 * then CALIB_DONE if all axes are quiet or CALIB_FAILED if movement occurred.
 */
calib_status_t calib_add(calib_t *c, const float g_dps[3]) {
    c->n++;
    float inv_n = 1.0f / (float)c->n;

    for (int i = 0; i < 3; i++) {
        float delta  = g_dps[i] - c->mean[i];
        c->mean[i]  += delta * inv_n;
        float delta2 = g_dps[i] - c->mean[i];
        c->m2[i]    += delta * delta2;
    }

    if (c->n < c->target) {
        return CALIB_BUSY;
    }

    /* Check unbiased sample variance against max_std^2 on all three axes. */
    float denom   = (c->n > 1u) ? (float)(c->n - 1u) : 1.0f;
    float max_var = c->max_std * c->max_std;
    for (int i = 0; i < 3; i++) {
        float var = c->m2[i] / denom;
        if (var > max_var) {
            return CALIB_FAILED;
        }
    }
    return CALIB_DONE;
}

/*
 * Read out the estimated gyroscope bias (sample mean) and optionally the
 * sample standard deviation for each axis, both in deg/s.
 */
void calib_result(const calib_t *c, float bias_dps[3], float std_dps[3]) {
    float denom = (c->n > 1u) ? (float)(c->n - 1u) : 1.0f;
    for (int i = 0; i < 3; i++) {
        if (bias_dps != NULL) {
            bias_dps[i] = c->mean[i];
        }
        if (std_dps != NULL) {
            float var = c->m2[i] / denom;
            std_dps[i] = (var > 0.0f) ? sqrtf(var) : 0.0f;
        }
    }
}
