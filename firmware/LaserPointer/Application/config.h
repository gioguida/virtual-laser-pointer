#ifndef CONFIG_H
#define CONFIG_H
/* -- Sampling (D1) -------------------------------------------- */
#define IMU_ODR_HZ              120u                /* 60, 120 or 240 */
#define DT_S                    (1.0f / (float)IMU_ODR_HZ)
#define WINDOW_SAMPLES          (IMU_ODR_HZ)        /* 1 s window */
#if     IMU_ODR_HZ == 60u
#define IMU_ODR_CODE            0x05u               /* CTRL1/2 ODR field */
#elif   IMU_ODR_HZ == 120u
#define IMU_ODR_CODE            0x06u
#elif   IMU_ODR_HZ == 240u
#define IMU_ODR_CODE            0x07u
#else
#error "IMU_ODR_HZ must be 60, 120 or 240"
#endif
#define IMU_SETTLE_SAMPLES      (IMU_ODR_HZ / 8u)   /* dropped after start/wake */
/* -- Algorithms (D3, D4) -------------------------------------- */
#define TILT_TAU_S              0.08f               /* EMA time constant */
#define TILT_BETA               (DT_S / (TILT_TAU_S + DT_S))
#define CF_TAU_S                0.40f               /* compl. filter */
#define CF_ALPHA                (CF_TAU_S / (CF_TAU_S + DT_S))

/* -- Calibration (D7) ----------------------------------------- */
#define CALIB_SAMPLES           (IMU_ODR_HZ)        /* 1 s still */
#define CALIB_MAX_STD_DPS       0.25f               /* tuned in Part 5 */

/* -- Mapping (D6) --------------------------------------------- */
#define MAP_RANGE               1000                /* x, y in [-1000, 1000] */
#define MAP_FULL_H_DEG          20.0f               /* +-20 deg = width */
#define MAP_FULL_V_DEG          12.0f               /* +-12 deg = height */
#define MAP_NOSE_AXIS           0                   /* 0: nose on x, 1: y */
#define MAP_SIGN_H_A            (+1)                /* signs: Part 4.1 */
#define MAP_SIGN_H_B            (+1)
#define MAP_SIGN_V              (+1)

/* -- Power (D9) ----------------------------------------------- */
#define IDLE_GYRO_DPS           1.5f                /* tuned in Part 8 */
#define IDLE_TIMEOUT_SAMPLES    (5u * IMU_ODR_HZ)   /* 5 s */
#define WAKE_THS_CODE           8u                  /* x 7.8125 mg */

/* -- Link (D8) ------------------------------------------------ */
#define LINK_BAUD               115200u
#define LINK_TX_BLOCKING        0
#define LINK_TX_DMA             1
#define LINK_TX_MODE            LINK_TX_BLOCKING    /* DMA: Part 7 */
#endif