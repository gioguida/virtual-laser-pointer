/*
 * config.h -- Central configuration for the Virtual Laser Pointer firmware.
 *
 * Keeps every tunable parameter in one place: sample rate (IMU_ODR_HZ), filter
 * time constants, calibration thresholds, screen mapping gains and axis signs,
 * inactivity sleep thresholds, and UART transmission mode (blocking vs. DMA).
 *
 * Every rate-dependent quantity (time step DT_S, EMA beta, complementary filter
 * alpha, frame byte budget, timeouts) is derived from IMU_ODR_HZ so switching
 * between 60, 120, and 240 Hz is a single-line change.
 *
 * Pure preprocessor definitions only (no HAL headers), so host tests can include
 * this file directly and share the exact same constants as the STM32 build.
 */

#ifndef CONFIG_H
#define CONFIG_H

/* -- Sampling (D1) --------------------------------------------------------- */
#define IMU_ODR_HZ              120u                /* Supported: 60, 120, 240 */
#define DT_S                    (1.0f / (float)IMU_ODR_HZ)
#define WINDOW_SAMPLES          (IMU_ODR_HZ)        /* 1 s reporting window    */

#if     IMU_ODR_HZ == 60u
#define IMU_ODR_CODE            0x05u               /* CTRL1/2 ODR field       */
#elif   IMU_ODR_HZ == 120u
#define IMU_ODR_CODE            0x06u
#elif   IMU_ODR_HZ == 240u
#define IMU_ODR_CODE            0x07u
#else
#error "IMU_ODR_HZ must be 60, 120 or 240"
#endif

/* Number of initial samples discarded after IMU startup or Stop 2 wake-up
 * while the MEMS gyroscope resonator stabilizes (~125 ms). */
#define IMU_SETTLE_SAMPLES      (IMU_ODR_HZ / 8u)

/* -- Algorithms (D3, D4, R9) ----------------------------------------------- */
/* Filter gains are derived from physical time constants so filter behavior
 * stays consistent if IMU_ODR_HZ is changed. */
#define TILT_TAU_S              0.08f               /* Algorithm A EMA tau [s] */
#define TILT_BETA               (DT_S / (TILT_TAU_S + DT_S))

#define CF_TAU_S                0.40f               /* Algorithm B CF tau [s]  */
#define CF_ALPHA                (CF_TAU_S / (CF_TAU_S + DT_S))

/* -- Gyroscope Bias Calibration (D7, R9) ----------------------------------- */
#define CALIB_SAMPLES           (IMU_ODR_HZ)        /* 1 s stationary window   */
#define CALIB_MAX_STD_DPS       0.25f               /* ~5x measured static std */

/* -- Screen Mapping & Ergonomics (D6, R3) ---------------------------------- */
/* Sensor-frame math never changes; board grip orientation lives only here. */
#define MAP_RANGE               1000                /* x, y in [-1000, +1000]  */
#define MAP_FULL_H_DEG          20.0f               /* +-20 deg = full width   */
#define MAP_FULL_V_DEG          12.0f               /* +-12 deg = full height  */
#define MAP_NOSE_AXIS           0                   /* 0: nose on X, 1: on Y   */
#define MAP_SIGN_H_A            (+1)                /* A horizontal direction  */
#define MAP_SIGN_H_B            (+1)                /* B yaw horizontal dir    */
#define MAP_SIGN_V              (+1)                /* Pitch vertical dir      */

/* -- Low-Power Idle Detection & Wake-Up (D9, R6, R9) ----------------------- */
#define IDLE_GYRO_DPS           1.5f                /* Below this = stationary */
#define IDLE_TIMEOUT_SAMPLES    (5u * IMU_ODR_HZ)   /* 5 s still -> Stop 2     */
#define WAKE_THS_CODE           8u                  /* 8 * 7.8125 mg = 62.5 mg */

/* -- Serial Link (D8, R4) -------------------------------------------------- */
#define LINK_BAUD               115200u
#define LINK_TX_BLOCKING        0
#define LINK_TX_DMA             1
#define LINK_TX_MODE            LINK_TX_DMA         /* Flip to BLOCKING for P2 */

/* Max bytes that fit safely inside one sample period at 8N1 (10 bits/byte),
 * minus an 8-byte safety margin (88 bytes at 115200 baud / 120 Hz). */
#define LINK_FRAME_BYTES        (LINK_BAUD / 10u / IMU_ODR_HZ - 8u)

/* -- Profiling Diagnostic Option (D11) ------------------------------------- */
/* Set to 1 temporarily to mask interrupts around tilt_step/cf_step and confirm
 * that the unmasked min cycle counts match true uninterrupted execution. */
#define PROF_IRQ_LOCK           0

#endif /* CONFIG_H */
