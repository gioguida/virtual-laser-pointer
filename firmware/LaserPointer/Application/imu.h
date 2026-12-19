/*
 * imu.h -- Public interface for the LSM6DSV16BX 6-axis IMU driver over SPI2.
 *
 * Exposes raw 16-bit sensor readings, EXTI interrupt flags driven by INT1
 * (120 Hz data-ready) and INT2 (Stop 2 motion wake-up), initialization,
 * 12-byte burst sampling, and wake-up arming/disarming for low-power mode.
 */

#ifndef IMU_H
#define IMU_H

#include <stdint.h>

/* Raw signed 16-bit sensor outputs in right-handed sensor frame [X, Y, Z]. */
typedef struct {
    int16_t g[3];           /* Gyroscope [LSB], 17.5 mdps/LSB at +-500 dps */
    int16_t a[3];           /* Accelerometer [LSB], 0.122 mg/LSB at +-4 g  */
} imu_raw_t;

/* Incremented in EXTI ISR on every INT1 data-ready pulse from the IMU. */
extern volatile uint32_t imu_drdy_count;

/* Set in EXTI ISR when INT2 fires a motion wake-up interrupt from Stop 2. */
extern volatile uint8_t  imu_wake_flag;

/* Verify WHO_AM_I, reset IMU, and configure +-4 g / +-500 dps @ IMU_ODR_HZ. */
int  imu_init(void);

/* Burst-read all 6 axes (12 bytes) in one SPI transaction, reordering accel. */
int  imu_read_raw(imu_raw_t *r);

/* Enable (on != 0) or disable (on == 0) the INT1 gyro data-ready pulse. */
void imu_set_drdy(int on);

/* Power down gyro, disable INT1, and arm latched motion wake-up on INT2. */
int  imu_wakeup_arm(uint8_t ths_code);

/* Disarm INT2 wake-up, clear latch, and re-enable gyro + INT1 data-ready. */
int  imu_wakeup_disarm(void);

#endif /* IMU_H */
