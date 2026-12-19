/*
 * compfilter.h -- Public interface for Algorithm B (complementary filter).
 *
 * Declares the cf_t state struct and functions to initialize the filter,
 * re-anchor roll and pitch directly from the accelerometer (used after Stop 2
 * wake-up), and step the 3-axis fusion update once per IMU sample.
 *
 * Pure C99 with no HAL dependencies; compiles identically on STM32 and PC.
 */

#ifndef COMPFILTER_H
#define COMPFILTER_H

#include "algo_types.h"
#include <stdbool.h>

/* Persistent state for Algorithm B's gyroscope + accelerometer fusion filter. */
typedef struct {
    float alpha;            /* Gyro weight in (0, 1); accel gets (1 - alpha)  */
    float dt;               /* Sample period [s], derived from 1 / IMU_ODR_HZ */
    float roll;             /* Fused roll angle [deg]                         */
    float pitch;            /* Fused pitch angle [deg]                        */
    float yaw;              /* Integrated yaw angle [deg] (gyro-only)         */
    bool  started;          /* False until anchored by first accel sample     */
} cf_t;

/* Initialize the complementary filter with blend factor alpha and step dt [s]. */
void cf_init(cf_t *f, float alpha, float dt);

/* Snap roll and pitch to the current accelerometer reading and zero yaw. */
void cf_reset_from_accel(cf_t *f, const sample_t *s);

/* Run one complementary filter update combining gyro integration and accel tilt. */
void cf_step(cf_t *f, const sample_t *s, angles_t *out);

#endif /* COMPFILTER_H */
