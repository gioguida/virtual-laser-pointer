#include "app.h"
#include "config.h"
#include "imu.h"
#include "main.h"
#include <stdint.h>
#include <stdio.h>

static uint32_t last_count = 0;
static uint32_t seq = 0;
static uint32_t missed = 0;
static uint32_t sample_count = 0;

// int __io_putchar(int ch) {
//     uint8_t c = (uint8_t)ch;
//     HAL_UART_Transmit(&huart2, &c, 1, 10);
//     return ch;
// }

static void wait_for_sample(uint32_t prev_count) {
    HAL_SuspendTick();
    __disable_irq();
    while (imu_drdy_count == prev_count) {
        __WFI();
        __enable_irq();
        __disable_irq();
    }
    __enable_irq();
    HAL_ResumeTick();
}

void app_init(void) {
    HAL_DBGMCU_EnableDBGStopMode();
    printf("I,boot\n");

    if (imu_init() != 0) {
        printf("E,imu,init,0\n");
        Error_Handler();
    }
    printf("I,imu,ok\n");

    last_count = imu_drdy_count;
    imu_raw_t r;
    for (uint32_t i = 0; i < IMU_SETTLE_SAMPLES; i++) {
        wait_for_sample(last_count);
        last_count = imu_drdy_count;
        imu_read_raw(&r);
    }
}

void app_loop(void) {
    imu_raw_t r;

    wait_for_sample(last_count);
    uint32_t now = imu_drdy_count;
    uint32_t gap = now - last_count - 1u;
    last_count = now;
    if (gap > 0u) {
        missed += gap;
        printf("E,missed,%lu\n", (unsigned long)missed);
    }

    imu_read_raw(&r);

    printf("R,%lu,%d,%d,%d,%d,%d,%d\n",
           (unsigned long)seq,
           r.g[0], r.g[1], r.g[2],
           r.a[0], r.a[1], r.a[2]);

    seq = (seq + 1u) % 1000u;
    sample_count++;

    if ((sample_count % (IMU_ODR_HZ / 2u)) == 0u) {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
}

