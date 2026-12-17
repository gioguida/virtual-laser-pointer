#include "imu.h"
#include "config.h"
#include "main.h"
#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_def.h"
#include "stm32l4xx_hal_gpio.h"
#include "stm32l4xx_hal_spi.h"
#include <stdint.h>

#define IMU_MAX_BURST 16u

static int imu_read(uint8_t reg, uint8_t *buf, uint16_t n) {
    uint8_t tx[1u + IMU_MAX_BURST] = {0};
    uint8_t rx[1u + IMU_MAX_BURST];

    if (n > IMU_MAX_BURST)
        return -1;

    tx[0] = reg | 0x80;
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi2, tx, rx, n + 1u, 2);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    if (status != HAL_OK)
        return -1;

    memcpy(buf, &rx[1], n);
    return 0;
}

static int imu_write(uint8_t reg, uint8_t value) {
    uint8_t tx[2u] = {0};

    tx[0] = reg & 0x7F;
    tx[1] = value;

    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi2, tx, 2, 2);
    HAL_GPIO_WritePin(IMU_CS_GPIO_Port, IMU_CS_Pin, GPIO_PIN_SET);

    if (status != HAL_OK)
        return -1;

    return 0;
}

int imu_init(void) {
    uint8_t id = 0;

    if ((imu_read(REG_WHO_AM_I, &id, 1) != 0) || (id != 0x71)) 
        return -1;
    if (imu_write(REG_CTRL3, 0x01) != 0) 
        return -1;

    uint32_t t0 = HAL_GetTick();
    uint8_t v = 0x01u;

    do {
        if (imu_read(REG_CTRL3, &v, 1) != 0)
            return -1;
        if ((HAL_GetTick() - t0) > 50u)
            return -1;
    } while (v & 0x01u);
    
    if (imu_write(REG_CTRL3, 0x44) != 0) 
        return -1;
    if (imu_write(REG_CTRL4, 0x02) != 0) 
        return -1;
    if (imu_write(REG_CTRL6, 0x02) != 0) 
        return -1;
    if (imu_write(REG_CTRL8, 0x01) != 0)
        return -1;
    if (imu_write(REG_CTRL1, IMU_ODR_CODE) != 0) 
        return -1;  
    if (imu_write(REG_CTRL2, IMU_ODR_CODE) != 0) 
        return -1;
    if (imu_write(REG_INT1_CTRL, 0x02) != 0) 
        return -1;
    return 0;
}

static int16_t le16(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int imu_read_raw(imu_raw_t *r) {
    uint8_t OUTX_L_G = 0x22;
    uint8_t buf[12] = {0};

    if (imu_read(OUTX_L_G, buf, 12) != 0)
        return -1;

    r->g[0] = le16(&buf[0]);
    r->g[1] = le16(&buf[2]);
    r->g[2] = le16(&buf[4]);

    r->a[0] = le16(&buf[10]); 
    r->a[1] = le16(&buf[8]); 
    r->a[2] = le16(&buf[6]);

    return 0;
}

void imu_set_drdy(int on) {
    uint8_t value = on ? 0x02 : 0x00;
    imu_write(REG_INT1_CTRL, value);
}

volatile uint32_t imu_drdy_count = 0;
volatile uint8_t  imu_wake_flag  = 0;

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
    if (pin == IMU_INT1_Pin)
        imu_drdy_count++;
    else if (pin == IMU_INT2_Pin)
        imu_wake_flag = 1;
}