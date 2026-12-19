/*
 * calib.h -- Public interface for online gyroscope zero-rate bias calibration.
 *
 * Collects a fixed window of raw (unbiased) gyroscope samples while the board
 * sits stationary and estimates both the mean offset (bias) and the sample
 * standard deviation on all three axes using Welford's online algorithm.
 * If any axis shows too much motion (std > max_std_dps), calibration fails so
 * the firmware retries rather than locking in a corrupted bias.
 *
 * Pure C99 with no HAL dependencies; compiles identically on STM32 and PC.
 */

#ifndef CALIB_H
#define CALIB_H

#include <stdint.h>

/* Return status of calib_add() on each incoming sample. */
typedef enum {
    CALIB_BUSY,             /* Still collecting samples               */
    CALIB_DONE,             /* Window complete and board stayed still */
    CALIB_FAILED            /* Window complete but motion detected    */
} calib_status_t;

/* O(1)-memory Welford running statistics for the 3 gyroscope axes. */
typedef struct {
    uint32_t n;             /* Samples accumulated so far             */
    uint32_t target;        /* Window length (e.g. 120 = 1 s)         */
    float    max_std;       /* Maximum allowed per-axis std [dps]     */
    float    mean[3];       /* Running sample mean per axis [dps]     */
    float    m2[3];         /* Running sum of squared deviations      */
} calib_t;

/* Reset accumulators and begin a new calibration window. */
void calib_start(calib_t *c, uint32_t n_samples, float max_std_dps);

/* Feed one unbiased gyro sample [dps]; returns BUSY, DONE, or FAILED. */
calib_status_t calib_add(calib_t *c, const float g_dps[3]);

/* Copy out the final per-axis bias [dps] and (if non-NULL) std [dps]. */
void calib_result(const calib_t *c, float bias_dps[3], float std_dps[3]);

#endif /* CALIB_H */
