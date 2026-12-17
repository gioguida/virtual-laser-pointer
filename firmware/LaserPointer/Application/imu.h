#ifndef IMU_H
#define IMU_H

#include "main.h"
#include "config.h"
#include "stm32l476xx.h"
#include "stm32l4xx_hal_def.h"
#include "stm32l4xx_hal_gpio.h"
#include "stm32l4xx_hal_spi.h"
#include <stdint.h>
#include <string.h>

typedef struct { 
    int16_t g[3]; 
    int16_t a[3]; 
} imu_raw_t;

extern volatile uint32_t imu_drdy_count;
extern volatile uint8_t  imu_wake_flag;

int imu_init(void);
int imu_read_raw(imu_raw_t *r);
void imu_set_drdy(int on);

#endif