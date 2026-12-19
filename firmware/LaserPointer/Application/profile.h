/*
 * profile.h -- Hardware cycle-counter profiling module using ARM DWT->CYCCNT.
 *
 * Provides lightweight inline helpers and PROF_BEGIN / PROF_END macros to time
 * individual pipeline stages (SPI read, Algorithm A/B, mapping, formatting,
 * UART TX, total awake busy time, Stop 2 wake-up, and the three peripheral
 * ISRs) with single-cycle (12.5 ns @ 80 MHz) resolution.
 *
 * Uses CMSIS Cortex-M4 registers via main.h, so this file is NOT included by
 * any of the pure C99 algorithm files.
 */

#ifndef PROFILE_H
#define PROFILE_H

#include "main.h"
#include <stdint.h>

/* Running min / mean / max accumulator for one profiled code section. */
typedef struct {
    uint32_t n;             /* Number of measurements recorded       */
    uint32_t min;           /* Shortest execution [CPU cycles]       */
    uint32_t max;           /* Longest execution [CPU cycles]        */
    uint64_t sum;           /* Total cycles (64-bit avoids overflow) */
} prof_t;

/* Measured cycle cost of an empty PROF_BEGIN/PROF_END pair (subtracted out). */
extern uint32_t prof_overhead;

/* Global ISR cycle accumulators updated inside Core/Src/stm32l4xx_it.c. */
extern prof_t prof_isr_exti;
extern prof_t prof_isr_uart;
extern prof_t prof_isr_dma;

/*
 * Enable the Cortex-M4 trace unit and start the 32-bit cycle counter.
 * Safe to call both at boot and again after waking from Stop 2.
 */
static inline void prof_enable(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* Return the current 32-bit free-running CPU cycle count. */
static inline uint32_t prof_now(void) {
    return DWT->CYCCNT;
}

/*
 * Fold one cycle measurement c into accumulator p, updating min, max, sum, and
 * sample count n.
 */
static inline void prof_add(prof_t *p, uint32_t c) {
    if (p->n == 0u || c < p->min) {
        p->min = c;
    }
    if (c > p->max) {
        p->max = c;
    }
    p->sum += c;
    p->n++;
}

/*
 * Compute elapsed cycles since start (modulo 2^32, wrap-safe up to ~53.7 s at
 * 80 MHz), subtract calibrated measurement overhead without underflow, and add
 * to accumulator p.
 */
static inline void prof_finish(prof_t *p, uint32_t start) {
    uint32_t elapsed = prof_now() - start;
    uint32_t net = (elapsed > prof_overhead) ? (elapsed - prof_overhead) : 0u;
    prof_add(p, net);
}

/* Measure and store the minimum empty-measurement overhead in prof_overhead. */
void prof_calibrate(void);

/* Zero out a profiling accumulator (interrupt-safe). */
void prof_reset(prof_t *p);

/* Print one "S,<name>,<n>,<min>,<mean>,<max>\n" line and atomically reset p. */
void prof_print_and_reset(const char *name, prof_t *p);

/* Convenience macros for timing a code block into a prof_t accumulator. */
#define PROF_BEGIN(t)       uint32_t t = prof_now()
#define PROF_END(t, stat)   prof_finish(&(stat), (t))

#endif /* PROFILE_H */
