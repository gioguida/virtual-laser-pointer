/*
 * algo_types.h -- Shared physical-unit data structures for the algorithm files.
 *
 * Defines sample_t (calibrated gyro in dps and accel in g), angles_t (Euler-like
 * roll, pitch, and yaw in degrees), sensor scale constants for +-4 g and +-500 dps,
 * and the inline raw-to-physical conversion helper sample_from_raw().
 *
 * Kept strictly pure C99 with zero STM32 HAL dependencies so the exact same
 * types and unit conversion run both on the STM32L476 and in host PC tests.
 */

#ifndef ALGO_TYPES_H
#define ALGO_TYPES_H

#include <stdint.h>

/* LSM6DSV16BX sensitivity constants (D14): +-4 g accel, +-500 dps gyro. */
#define ACC_G_PER_LSB           0.000122f           /* 0.122 mg/LSB  */
#define GYRO_DPS_PER_LSB        0.0175f             /* 17.5 mdps/LSB */
#define RAD2DEG                 57.29578f           /* 180 / pi      */

/* One IMU measurement in physical units, in the sensor's right-handed XYZ frame. */
typedef struct {
    float g_dps[3];         /* Angular rate [deg/s] with gyro bias subtracted */
    float a_g[3];           /* Specific force [g]                             */
} sample_t;

/* Orientation output produced by Algorithm A or Algorithm B, in degrees. */
typedef struct {
    float roll_deg;         /* Rotation about sensor +X */
    float pitch_deg;        /* Rotation about sensor +Y */
    float yaw_deg;          /* Rotation about sensor +Z (0 for Algorithm A) */
} angles_t;

/*
 * Convert raw 16-bit signed IMU readings into physical units (dps and g)
 * and subtract the calibrated gyroscope zero-rate bias (in dps).
 * Pass a zero array for bias_dps when collecting raw gyro samples during
 * calibration.
 */
static inline void sample_from_raw(const int16_t g[3], const int16_t a[3],
                                   const float bias_dps[3], sample_t *s) {
    for (int i = 0; i < 3; i++) {
        s->g_dps[i] = (float)g[i] * GYRO_DPS_PER_LSB - bias_dps[i];
        s->a_g[i]   = (float)a[i] * ACC_G_PER_LSB;
    }
}

#endif /* ALGO_TYPES_H */
