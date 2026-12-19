/*
 * power.h -- Public interface for inactivity detection and Stop 2 deep sleep.
 *
 * Tracks consecutive motionless samples using the bias-corrected gyroscope
 * (which reads ~0 dps at rest in any orientation) and manages the 7-step
 * hardware sequence to enter STM32L476 Stop 2 mode, wake on IMU INT2 motion,
 * restore the 80 MHz PLL clock tree, and re-enable normal sampling (D9, R6).
 */

#ifndef POWER_H
#define POWER_H

#include "algo_types.h"
#include <stdbool.h>
#include <stdint.h>

/* Reset the inactivity sample counter to zero. */
void power_init(void);

/* Update stillness counter with sample s; returns true once idle timeout hits. */
bool power_idle_update(const sample_t *s);

/* Execute the full Stop 2 sleep/wake sequence; returns wake busy cycles if non-NULL. */
void power_enter_stop2(uint32_t *wake_cycles_out);

#endif /* POWER_H */
