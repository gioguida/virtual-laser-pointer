/*
 * tilt.h -- Public interface for Algorithm A (accelerometer tilt + EMA).
 *
 * Declares the tilt_t filter state struct and its two functions: tilt_init()
 * to configure the smoothing factor and reset state, and tilt_step() to compute
 * smoothed roll and pitch from a single accelerometer sample.
 *
 * Pure C99 with no HAL dependencies; compiles identically on STM32 and PC.
 */

#ifndef TILT_H
#define TILT_H

#include "algo_types.h"
#include <stdbool.h>

/* Persistent state for Algorithm A's exponential moving average filter. */
typedef struct {
    float beta;             /* EMA smoothing weight in (0, 1]; larger = faster */
    float roll;             /* Current filtered roll [deg]                     */
    float pitch;            /* Current filtered pitch [deg]                    */
    bool  started;          /* False until the first sample anchors the filter */
} tilt_t;

/* Reset Algorithm A and store its EMA smoothing factor beta. */
void tilt_init(tilt_t *t, float beta);

/* Run one Algorithm A update from accelerometer data; sets yaw_deg to 0. */
void tilt_step(tilt_t *t, const sample_t *s, angles_t *out);

#endif /* TILT_H */
