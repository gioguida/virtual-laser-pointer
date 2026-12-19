/*
 * imu.c -- Minimal SPI2 driver for the LSM6DSV16BX 6-axis IMU (R1, R2, R6).
 *
 * Communicates with the IMU over SPI2 (5 Mbit/s, mode 0, manual CS on PB12).
 * Handles two hardware quirks specific to the LSM6DSV16BX:
 *   1. Pulsed data-ready (CTRL4 = 0x02) so a missed read or debugger pause
 *      cannot freeze the rising-edge EXTI12 line permanently high.
 *   2. Accelerometer output registers (0x28..0x2D) are ordered Z, Y, X rather
 *      than X, Y, Z; imu_read_raw() reorders them into [X, Y, Z] so the rest
 *      of the firmware sees a standard right-handed sensor frame.
 *
 * Also configures the IMU's hardware slope-filter wake-up detector on INT2
 * (latched mode) so the STM32 can enter Stop 2 and wake on motion.
 */

#include "imu.h"
#include "config.h"
#include "main.h"
#include <string.h>

/* LSM6DSV16BX register addresses (verified against lab driver regs YAML). */
#define REG_INT1_CTRL       0x0Du   /* b1: INT1_DRDY_G                       */
#define REG_WHO_AM_I        0x0Fu   /* Fixed ID: 0x71                        */
#define REG_CTRL1           0x10u   /* Accel op-mode + ODR                   */
#define REG_CTRL2           0x11u   /* Gyro op-mode + ODR (0 = power-down)   */
#define REG_CTRL3           0x12u   /* b6: BDU, b2: IF_INC, b0: SW_RESET     */
#define REG_CTRL4           0x13u   /* b1: DRDY_PULSED                       */
#define REG_CTRL6           0x15u   /* Gyro full-scale (2 = +-500 dps)       */
#define REG_CTRL8           0x17u   /* Accel full-scale (1 = +-4 g)          */
#define REG_ALL_INT_SRC     0x1Du   /* Reading clears latched interrupts     */
#define REG_OUTX_L_G        0x22u   /* 12-byte burst start: G(X,Y,Z), A(Z,Y,X) */
#define REG_FUNC_EN         0x50u   /* b7: INTERRUPTS_ENABLE                 */
#define REG_TAP_CFG0        0x56u   /* b0: LIR (latched), b4: SLOPE_FDS (0)  */
#define REG_WAKE_UP_THS     0x5Bu   /* b5..0: WK_THS (7.8125 mg/LSB @ +-4 g) */
#define REG_WAKE_UP_DUR     0x5Cu   /* b6..5: WAKE_DUR (0 = 1 sample)        */
#define REG_MD2_CFG         0x5Fu   /* b5: INT2_WU                           */

#define IMU_WHO_AM_I_VAL    0x71u
#define IMU_MAX_BURST       16u

volatile uint32_t imu_drdy_count = 0u;
volatile uint8_t  imu_wake_flag  = 0u;

/*
 * Read n consecutive IMU registers starting at reg using a full-duplex SPI2
 * transfer (bit 7 = 1 marks a read). Returns 0 on success, -1 on error.
 */
static int imu_read(uint8_t reg, uint8_t *buf, uint16_t n) {
    uint8_t tx[1u + IMU_MAX_BURST] = {0};
    uint8_t rx[1u + IMU_MAX_BURST];

    if (n > IMU_MAX_BURST) {
        return -1;
    }

    tx[0] = (uint8_t)(reg | 0x80u);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, (uint16_t)(n + 1u), 2u);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    if (status != HAL_OK) {
        return -1;
    }

    memcpy(buf, &rx[1], n);
    return 0;
}

/*
 * Write a single byte value to IMU register reg over SPI2 (bit 7 = 0 marks a
 * write). Returns 0 on success, -1 on HAL SPI error.
 */
static int imu_write(uint8_t reg, uint8_t value) {
    uint8_t tx[2];
    tx[0] = (uint8_t)(reg & 0x7Fu);
    tx[1] = value;

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, tx, 2u, 2u);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    return (status == HAL_OK) ? 0 : -1;
}

/* Decode two little-endian bytes from the IMU into a signed 16-bit sample. */
static int16_t le16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

/*
 * Initialize the LSM6DSV16BX: check WHO_AM_I, perform a software reset (since
 * the IMU keeps its state across MCU resets), enable BDU + auto-increment +
 * pulsed data-ready, set +-4 g / +-500 dps at IMU_ODR_HZ, and route gyro
 * data-ready to INT1. Returns 0 on success, -1 on failure.
 */
int imu_init(void) {
    uint8_t id = 0u;
    if (imu_read(REG_WHO_AM_I, &id, 1u) != 0 || id != IMU_WHO_AM_I_VAL) {
        return -1;
    }

    /* Software reset and poll until the self-clearing SW_RESET bit drops. */
    if (imu_write(REG_CTRL3, 0x01u) != 0) {
        return -1;
    }
    uint32_t t0 = HAL_GetTick();
    uint8_t v = 0x01u;
    do {
        if (imu_read(REG_CTRL3, &v, 1u) != 0) {
            return -1;
        }
        if ((HAL_GetTick() - t0) > 50u) {
            return -1;
        }
    } while (v & 0x01u);

    /* Configure operating modes, full-scale ranges, ODR, and INT1 DRDY pulse. */
    if (imu_write(REG_CTRL3,     0x44u)        != 0) return -1; /* BDU + IF_INC */
    if (imu_write(REG_CTRL4,     0x02u)        != 0) return -1; /* DRDY_PULSED  */
    if (imu_write(REG_CTRL6,     0x02u)        != 0) return -1; /* +-500 dps    */
    if (imu_write(REG_CTRL8,     0x01u)        != 0) return -1; /* +-4 g        */
    if (imu_write(REG_CTRL1,     IMU_ODR_CODE) != 0) return -1; /* Accel ODR    */
    if (imu_write(REG_CTRL2,     IMU_ODR_CODE) != 0) return -1; /* Gyro ODR     */
    if (imu_write(REG_INT1_CTRL, 0x02u)        != 0) return -1; /* INT1 DRDY_G  */

    return 0;
}

/*
 * Read all 6 sensor axes in a single 12-byte SPI burst starting at OUTX_L_G.
 * Reorders the accelerometer channels from the chip's native Z, Y, X layout
 * (0x28..0x2D) into standard [X, Y, Z]. Returns 0 on success, -1 on error.
 */
int imu_read_raw(imu_raw_t *r) {
    uint8_t buf[12];
    if (imu_read(REG_OUTX_L_G, buf, 12u) != 0) {
        return -1;
    }

    r->g[0] = le16(&buf[0]);
    r->g[1] = le16(&buf[2]);
    r->g[2] = le16(&buf[4]);

    /* LSM6DSV16BX stores accel outputs in Z, Y, X order! */
    r->a[0] = le16(&buf[10]);   /* X */
    r->a[1] = le16(&buf[8]);    /* Y */
    r->a[2] = le16(&buf[6]);    /* Z */

    return 0;
}

/*
 * Turn the INT1 gyro data-ready pulse on (non-zero) or off (0).
 */
void imu_set_drdy(int on) {
    imu_write(REG_INT1_CTRL, on ? 0x02u : 0x00u);
}

/*
 * Prepare the IMU for STM32 Stop 2 sleep (R6): disable 120 Hz INT1 pulses,
 * power down the gyroscope (leaving only the accelerometer running), enable
 * the slope-filter wake-up detector at threshold ths_code * 7.8125 mg routed
 * to INT2 in latched mode, and clear any stale latched status so INT2 starts low.
 */
int imu_wakeup_arm(uint8_t ths_code) {
    uint8_t dummy = 0u;
    if (imu_write(REG_INT1_CTRL,   0x00u)                    != 0) return -1;
    if (imu_write(REG_CTRL2,       0x00u)                    != 0) return -1;
    if (imu_write(REG_TAP_CFG0,    0x01u)                    != 0) return -1;
    if (imu_write(REG_WAKE_UP_DUR, 0x00u)                    != 0) return -1;
    if (imu_write(REG_WAKE_UP_THS, (uint8_t)(ths_code & 0x3Fu)) != 0) return -1;
    if (imu_write(REG_FUNC_EN,     0x80u)                    != 0) return -1;
    if (imu_write(REG_MD2_CFG,     0x20u)                    != 0) return -1;
    if (imu_read(REG_ALL_INT_SRC,  &dummy, 1u)               != 0) return -1;
    return 0;
}

/*
 * Restore normal 6-axis sampling after waking from Stop 2: disable the wake-up
 * interrupt, read ALL_INT_SRC so the latched INT2 line drops back low (critical
 * for future sleep cycles!), power the gyroscope back on, and re-enable INT1.
 */
int imu_wakeup_disarm(void) {
    uint8_t dummy = 0u;
    if (imu_write(REG_MD2_CFG,     0x00u)        != 0) return -1;
    if (imu_write(REG_FUNC_EN,     0x00u)        != 0) return -1;
    if (imu_read(REG_ALL_INT_SRC,  &dummy, 1u)   != 0) return -1;
    if (imu_write(REG_CTRL2,       IMU_ODR_CODE) != 0) return -1;
    if (imu_write(REG_INT1_CTRL,   0x02u)        != 0) return -1;
    return 0;
}

/*
 * HAL GPIO EXTI callback shared by IMU_INT1 (PA12, data-ready) and IMU_INT2
 * (PA11, Stop 2 wake-up). Keeps ISR work minimal: one increment or flag set.
 */
void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if (pin == IMU_INT1_Pin) {
        imu_drdy_count++;
    } else if (pin == IMU_INT2_Pin) {
        imu_wake_flag = 1u;
    }
}
