/*
 * profile.c -- Calibration, reset, and formatted reporting for DWT profiling.
 *
 * Implements prof_calibrate() to remove the fixed cycle overhead of reading
 * DWT->CYCCNT itself, plus interrupt-safe reset and CSV-style reporting
 * ("S,<name>,<n>,<min>,<mean>,<max>") triggered by the console 's' command.
 * Also defines the three global ISR accumulators instrumented in stm32l4xx_it.c.
 */

#include "profile.h"
#include <stdio.h>

uint32_t prof_overhead = 0u;

prof_t prof_isr_exti = {0};
prof_t prof_isr_uart = {0};
prof_t prof_isr_dma  = {0};

/*
 * Run 100 back-to-back empty cycle-counter reads and record the shortest
 * interval into prof_overhead so tiny functions (map, fmt) are not biased by
 * the stopwatch itself.
 */
void prof_calibrate(void) {
    uint32_t best = 0xFFFFFFFFu;
    prof_overhead = 0u;

    for (uint32_t i = 0u; i < 100u; i++) {
        uint32_t t0 = prof_now();
        uint32_t dt = prof_now() - t0;
        if (dt < best) {
            best = dt;
        }
    }
    prof_overhead = best;
}

/*
 * Clear a profiling accumulator with interrupts masked so an ISR updating
 * prof_isr_* cannot race with the reset.
 */
void prof_reset(prof_t *p) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    p->n   = 0u;
    p->min = 0u;
    p->max = 0u;
    p->sum = 0u;
    __set_PRIMASK(primask);
}

/*
 * Atomically snapshot and reset accumulator p, then queue a single integer
 * statistics line "S,<name>,<n>,<min>,<mean>,<max>\n" via printf (routed into
 * the link text queue). Prints zeros if no samples were collected yet.
 */
void prof_print_and_reset(const char *name, prof_t *p) {
    prof_t snap;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    snap   = *p;
    p->n   = 0u;
    p->min = 0u;
    p->max = 0u;
    p->sum = 0u;
    __set_PRIMASK(primask);

    uint32_t mean = (snap.n > 0u) ? (uint32_t)(snap.sum / snap.n) : 0u;
    printf("S,%s,%lu,%lu,%lu,%lu\n",
           name,
           (unsigned long)snap.n,
           (unsigned long)snap.min,
           (unsigned long)mean,
           (unsigned long)snap.max);
}
