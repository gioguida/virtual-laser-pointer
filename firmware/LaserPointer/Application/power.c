/*
 * power.c -- Inactivity detection and STM32L476 Stop 2 sleep/wake manager.
 *
 * Level-2 low power (D9, R6): when max(|gx|, |gy|, |gz|) stays below
 * IDLE_GYRO_DPS for IDLE_TIMEOUT_SAMPLES consecutive samples (5 s = 600
 * samples), the pointer enters Stop 2 while retaining all SRAM (including the
 * calibrated gyroscope bias).
 *
 * Inside power_enter_stop2(), the exact 7-step hardware sequence prevents
 * truncated UART bytes, immediate spurious wake-ups, stuck INT2 lines on
 * subsequent sleeps, and post-wake baud-rate corruption:
 *   1. Send "I,sleep\n" and drain the UART until the final stop bit leaves TX.
 *   2. Arm IMU INT2 latched slope-filter wake-up and power down gyro + INT1.
 *   3. Wait ~2 sample periods and clear stale EXTI/NVIC pending flags.
 *   4. Turn off both board LEDs so GPIO outputs do not waste milliamps.
 *   5. Suspend SysTick and execute HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI).
 *   6. Restore the 80 MHz PLL clock tree (SystemClock_Config) and SysTick.
 *   7. Disarm INT2 (clearing its latch), power gyro + INT1 back on, log "I,wake".
 */

#include "power.h"
#include "config.h"
#include "imu.h"
#include "link.h"
#include "main.h"
#include "profile.h"
#include <math.h>
#include <stdio.h>

/* Defined in Core/Src/main.c (CubeMX does not export it in main.h). */
extern void SystemClock_Config(void);

static uint32_t still_count;

/*
 * Turn off both status LEDs before entering Stop 2 (GPIO output latches stay
 * driven during Stop 2 and would draw several milliamps if left on).
 */
static void leds_off(void) {
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);
}

/* Reset the consecutive-still-samples counter. */
void power_init(void) {
    still_count = 0u;
}

/*
 * Check whether the board is stationary on this sample by comparing the
 * largest absolute bias-corrected gyro rate against IDLE_GYRO_DPS. Returns
 * true once IDLE_TIMEOUT_SAMPLES consecutive still samples have elapsed.
 */
bool power_idle_update(const sample_t *s) {
    float peak = fabsf(s->g_dps[0]);
    float gy   = fabsf(s->g_dps[1]);
    float gz   = fabsf(s->g_dps[2]);
    if (gy > peak) peak = gy;
    if (gz > peak) peak = gz;

    if (peak < IDLE_GYRO_DPS) {
        still_count++;
    } else {
        still_count = 0u;
    }

    if (still_count >= IDLE_TIMEOUT_SAMPLES) {
        still_count = 0u;
        return true;
    }
    return false;
}

/*
 * Enter STM32L476 Stop 2 mode and block until the IMU raises INT2 on motion.
 * Restores the 80 MHz clock tree, DWT cycle counter, SysTick, and IMU 6-axis
 * sampling before returning. If wake_cycles_out is non-NULL, stores the CPU
 * cycles spent waking up from SystemClock_Config() through imu_wakeup_disarm().
 */
void power_enter_stop2(uint32_t *wake_cycles_out) {
    /* (1) Announce sleep and flush every pending byte off the wire first. */
    printf("I,sleep\n");
    link_drain();

    /* (2) Stop 120 Hz INT1 pulses, power down gyro, arm INT2 wake-up. */
    imu_wakeup_arm(WAKE_THS_CODE);

    /* (3) Wait out any in-flight INT1 pulse and clear pending EXTI/NVIC bits. */
    HAL_Delay((2u * 1000u) / IMU_ODR_HZ + 1u);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_INT1_Pin | IMU_INT2_Pin);
    HAL_NVIC_ClearPendingIRQ(EXTI15_10_IRQn);
    imu_wake_flag = 0u;

    /* (4) Extinguish LEDs so pins do not source current during Stop 2. */
    leds_off();

    /* (5) Suspend SysTick to close the wake-on-tick race, then enter Stop 2. */
    HAL_SuspendTick();
    HAL_PWREx_EnterSTOP2Mode(PWR_STOPENTRY_WFI);

    /* ---- CPU halts here; resumes immediately below when PA11 (INT2) rises ---- */

    /* (6) Waking from Stop 2 leaves SYSCLK on 4 MHz MSI: restore 80 MHz PLL. */
    SystemClock_Config();
    HAL_ResumeTick();
    prof_enable();
    uint32_t t_wake_start = prof_now();

    /* (7) Release latched INT2, power gyro back on, and re-enable INT1 DRDY. */
    imu_wakeup_disarm();
    printf("I,wake\n");

    if (wake_cycles_out != NULL) {
        uint32_t dt = prof_now() - t_wake_start;
        *wake_cycles_out = (dt > prof_overhead) ? (dt - prof_overhead) : 0u;
    }

    still_count = 0u;
}
