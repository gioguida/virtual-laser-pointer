/*
 * app.c -- Top-level finite state machine and 120 Hz sampling pipeline.
 *
 * Orchestrates the entire Virtual Laser Pointer firmware through three states:
 *   - STATE_CALIBRATE: collects 1 s (120 samples) of unbiased gyro readings
 *     via Welford's algorithm (calib.c), blinking LED2 at 4 Hz. Retries
 *     automatically with a fast blink if the board moves during calibration.
 *   - STATE_ACTIVE: wakes on every IMU INT1 data-ready pulse (120 Hz), reads
 *     all 6 axes over SPI2, subtracts gyro bias, runs Algorithm A (tilt.c) or
 *     Algorithm B (compfilter.c) — or both in log mode — maps angles to
 *     normalized [-1000, +1000] coordinates (mapping.c), handles debounced
 *     buttons and UART commands, transmits one framed line via link.c, and
 *     monitors inactivity (in normal mode) to trigger Stop 2 after 5 s.
 *   - STATE_STOP2: delegates deep sleep and INT2 wake-up to power.c, discards
 *     gyro settle samples after waking, re-anchors both filters from gravity,
 *     and recenters both maps while keeping the calibrated gyro bias in SRAM.
 *
 * Every pipeline stage (spi, algoA, algoB, map, fmt, tx, busy, wake) is timed
 * with DWT->CYCCNT (profile.h) and reported/reset on the 's' console command.
 */

#include "app.h"
#include "algo_types.h"
#include "buttons.h"
#include "calib.h"
#include "compfilter.h"
#include "config.h"
#include "imu.h"
#include "link.h"
#include "main.h"
#include "mapping.h"
#include "power.h"
#include "profile.h"
#include "tilt.h"
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* Firmware state machine states (Figure in Part 5 / BLUEPRINT §3). */
typedef enum {
    STATE_CALIBRATE,
    STATE_ACTIVE,
    STATE_STOP2
} app_state_t;

/* Algorithm selector indices (also index into the map[2] array). */
enum {
    ALGO_A = 0,
    ALGO_B = 1
};

/* P-line flags bitmask (Table in Part 3 / R4). */
#define FLAG_LASER_ON   (1u << 0)
#define FLAG_ALGO_B     (1u << 1)
#define FLAG_MISSED     (1u << 2)

/* Application state and algorithm instances. */
static app_state_t state;
static uint8_t     active_algo;
static bool        laser_on;
static bool        log_mode;

static tilt_t      tilt;
static cf_t        cf;
static map_t       map[2];
static calib_t     calib;

static float       gyro_bias[3];
static float       last_h;
static float       last_v;

/* Timing, sequence, and calibration-LED counters. */
static uint32_t    last_count;
static uint32_t    seq;
static uint32_t    missed;
static uint32_t    calib_tick;
static uint32_t    calib_fail_blink;

/* Per-stage DWT cycle profiling accumulators (P1, P2). */
static prof_t      prof_algo_a;
static prof_t      prof_algo_b;
static prof_t      prof_map;
static prof_t      prof_fmt;
static prof_t      prof_spi;
static prof_t      prof_tx;
static prof_t      prof_busy;
static prof_t      prof_wake;

/*
 * Race-free sleep loop (R7) waiting for the next IMU INT1 data-ready pulse.
 * Suspends SysTick while waiting so the 1 kHz tick does not wake the core
 * eight times per sample period for no work.
 */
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

/*
 * Discard IMU_SETTLE_SAMPLES samples after startup or Stop 2 wake-up so the
 * MEMS gyroscope resonator stabilizes before we calibrate or integrate.
 * If busy_cycles_acc is non-NULL, accumulates only the awake SPI-read cycles
 * (not the WFI sleep intervals) for View 2 wake-up energy accounting.
 */
static void discard_settle_samples(uint32_t *busy_cycles_acc) {
    imu_raw_t raw;
    last_count = imu_drdy_count;
    for (uint32_t i = 0u; i < IMU_SETTLE_SAMPLES; i++) {
        wait_for_sample(last_count);
        uint32_t t0 = prof_now();
        last_count = imu_drdy_count;
        imu_read_raw(&raw);
        if (busy_cycles_acc != NULL) {
            uint32_t dt = prof_now() - t0;
            *busy_cycles_acc += (dt > prof_overhead) ? (dt - prof_overhead) : 0u;
        }
    }
}

/* Update LED1 to show the active algorithm: off = A (tilt), on = B (fusion). */
static void update_algo_led(void) {
    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin,
                      (active_algo == ALGO_B) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* Round a floating-point value to the nearest signed 32-bit integer. */
static int32_t round_i32(float v) {
    return (int32_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/*
 * Extract horizontal and vertical pointing angles [deg] from sensor-frame
 * angles according to the active algorithm and MAP_NOSE_AXIS (R3).
 */
static void pick_hv(uint8_t alg, const angles_t *ang, float *h, float *v) {
#if MAP_NOSE_AXIS == 0
    *v = ang->pitch_deg;
    *h = (alg == ALGO_A) ? ang->roll_deg : ang->yaw_deg;
#else
    *v = ang->roll_deg;
    *h = (alg == ALGO_A) ? ang->pitch_deg : ang->yaw_deg;
#endif
}

/* Print the active gyroscope bias as integer millidegrees per second (R5). */
static void print_bias(void) {
    int32_t bx = round_i32(gyro_bias[0] * 1000.0f);
    int32_t by = round_i32(gyro_bias[1] * 1000.0f);
    int32_t bz = round_i32(gyro_bias[2] * 1000.0f);
    printf("I,bias,%ld,%ld,%ld\n", (long)bx, (long)by, (long)bz);
}

/* Queue the console help banner as compact I-lines. */
static void print_help(void) {
    printf("I,help,a/b:algo m:log c:cal r:center\n");
    printf("I,help,s:stats z:sleep l:laser h:help\n");
}

/* Zero all pipeline and ISR cycle accumulators so the next window starts clean. */
static void reset_all_profiles(void) {
    prof_reset(&prof_algo_a);
    prof_reset(&prof_algo_b);
    prof_reset(&prof_map);
    prof_reset(&prof_fmt);
    prof_reset(&prof_spi);
    prof_reset(&prof_tx);
    prof_reset(&prof_busy);
    prof_reset(&prof_wake);
    prof_reset(&prof_isr_exti);
    prof_reset(&prof_isr_uart);
    prof_reset(&prof_isr_dma);
}

/* Print every profiling statistic as an S-line and reset its accumulator. */
static void print_stats(void) {
    prof_print_and_reset("algoA",    &prof_algo_a);
    prof_print_and_reset("algoB",    &prof_algo_b);
    prof_print_and_reset("map",      &prof_map);
    prof_print_and_reset("fmt",      &prof_fmt);
    prof_print_and_reset("spi",      &prof_spi);
    prof_print_and_reset("tx",       &prof_tx);
    prof_print_and_reset("busy",     &prof_busy);
    prof_print_and_reset("isr_exti", &prof_isr_exti);
    prof_print_and_reset("isr_uart", &prof_isr_uart);
    prof_print_and_reset("isr_dma",  &prof_isr_dma);
    prof_print_and_reset("wake",     &prof_wake);
    printf("S,missed,%lu\n", (unsigned long)missed);
    printf("S,drops,%lu\n",  (unsigned long)link_drops());
}

/*
 * Format and enqueue one 20-byte pointer stream line:
 *     "P,<seq(3)>,<x(4,sign)>,<y(4,sign)>,<flags>\n"
 */
static void send_pointer_line(uint32_t sample_seq, int16_t x, int16_t y, uint8_t flags) {
    char buf[32];
    char *p = buf;

    *p++ = 'P';
    *p++ = ',';
    p = fmt_int(p, (int32_t)sample_seq, 3u, false);
    *p++ = ',';
    p = fmt_int(p, (int32_t)x, 4u, true);
    *p++ = ',';
    p = fmt_int(p, (int32_t)y, 4u, true);
    *p++ = ',';
    p = fmt_int(p, (int32_t)flags, 0u, false);
    *p++ = '\n';

    link_line(buf, (uint16_t)(p - buf));
}

/*
 * Format and enqueue one extended log/compare stream line (R5):
 *     "R,<seq>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<rollA>,<pitchA>,<rollB>,<pitchB>,<yawB>\n"
 * Gyro/accel values are raw LSB (gyro without bias subtracted); angles are in
 * hundredths of a degree (0.01 deg) so no float printf is required.
 */
static void send_log_line(uint32_t sample_seq, const imu_raw_t *r,
                          const angles_t *ang_a, const angles_t *ang_b) {
    char buf[128];
    char *p = buf;

    *p++ = 'R';
    *p++ = ',';
    p = fmt_int(p, (int32_t)sample_seq, 3u, false);

    for (int i = 0; i < 3; i++) {
        *p++ = ',';
        p = fmt_int(p, r->g[i], 0u, false);
    }
    for (int i = 0; i < 3; i++) {
        *p++ = ',';
        p = fmt_int(p, r->a[i], 0u, false);
    }

    int32_t ang_cdeg[5] = {
        round_i32(ang_a->roll_deg  * 100.0f),
        round_i32(ang_a->pitch_deg * 100.0f),
        round_i32(ang_b->roll_deg  * 100.0f),
        round_i32(ang_b->pitch_deg * 100.0f),
        round_i32(ang_b->yaw_deg   * 100.0f)
    };
    for (int i = 0; i < 5; i++) {
        *p++ = ',';
        p = fmt_int(p, ang_cdeg[i], 0u, false);
    }
    *p++ = '\n';

    link_line(buf, (uint16_t)(p - buf));
}

/* Switch between Algorithm A and Algorithm B, re-anchoring the new filter. */
static void select_algorithm(uint8_t alg) {
    if (active_algo == alg) {
        return;
    }
    active_algo = alg;
    if (alg == ALGO_A) {
        tilt_init(&tilt, TILT_BETA);
    } else {
        cf_init(&cf, CF_ALPHA, DT_S);
    }
    update_algo_led();
    printf("I,algo,%c\n", (alg == ALGO_B) ? 'B' : 'A');
}

/* Enter STATE_CALIBRATE and start a fresh 1-second stationary gyro window. */
static void start_calibration(void) {
    state            = STATE_CALIBRATE;
    calib_tick       = 0u;
    calib_fail_blink = 0u;
    calib_start(&calib, CALIB_SAMPLES, CALIB_MAX_STD_DPS);
    printf("I,calib,start\n");
}

/* Act on debounced rising-edge button presses from buttons_poll(). */
static void handle_buttons(uint8_t events) {
    if (events & BTN_EVT_UP) {
        map_recenter(&map[active_algo], last_h, last_v);
        printf("I,recenter\n");
    }
    if (events & BTN_EVT_DOWN) {
        laser_on = !laser_on;
        printf("I,laser,%d\n", laser_on ? 1 : 0);
    }
    if (events & BTN_EVT_RIGHT) {
        select_algorithm((active_algo == ALGO_A) ? ALGO_B : ALGO_A);
    }
}

/* Drain and execute all single-character commands received over UART RX. */
static void handle_commands(void) {
    int ch;
    while ((ch = link_getc()) >= 0) {
        switch (ch) {
        case 'a':
            select_algorithm(ALGO_A);
            break;
        case 'b':
            select_algorithm(ALGO_B);
            break;
        case 'm':
            log_mode = !log_mode;
            if (log_mode) {
                tilt_init(&tilt, TILT_BETA);
                cf_init(&cf, CF_ALPHA, DT_S);
                printf("I,mode,log\n");
                print_bias();
            } else {
                printf("I,mode,normal\n");
            }
            power_init();
            break;
        case 'c':
            start_calibration();
            break;
        case 'r':
            map_recenter(&map[active_algo], last_h, last_v);
            printf("I,recenter\n");
            break;
        case 'l':
            laser_on = !laser_on;
            printf("I,laser,%d\n", laser_on ? 1 : 0);
            break;
        case 's':
            print_stats();
            break;
        case 'z':
            if (state == STATE_ACTIVE) {
                state = STATE_STOP2;
            } else {
                printf("E,state,cal\n");
            }
            break;
        case 'h':
            print_help();
            break;
        case '\r':
        case '\n':
            break;
        default:
            printf("E,cmd,%c\n", (char)ch);
            break;
        }
    }
}

/*
 * Run one sample while in STATE_CALIBRATE: feed unbiased gyro data to Welford's
 * estimator, blink LED2 (4 Hz normally, ~15 Hz briefly after a motion retry),
 * and transition to STATE_ACTIVE once a quiet 1 s window completes.
 */
static void step_calibrate(const imu_raw_t *raw) {
    static const float zero_bias[3] = {0.0f, 0.0f, 0.0f};
    sample_t s;
    sample_from_raw(raw->g, raw->a, zero_bias, &s);

    calib_tick++;
    uint32_t blink_period = (calib_fail_blink > 0u)
                                ? (IMU_ODR_HZ / 30u)   /* ~15 Hz fast blink */
                                : (IMU_ODR_HZ / 8u);   /* 4 Hz cal blink    */
    if (blink_period == 0u) {
        blink_period = 1u;
    }
    if ((calib_tick % blink_period) == 0u) {
        HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
    }
    if (calib_fail_blink > 0u) {
        calib_fail_blink--;
    }

    calib_status_t st = calib_add(&calib, s.g_dps);
    if (st == CALIB_DONE) {
        calib_result(&calib, gyro_bias, NULL);
        HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);

        /* Re-anchor both filters and recenter both maps to the calibrated pose. */
        sample_from_raw(raw->g, raw->a, gyro_bias, &s);
        tilt_init(&tilt, TILT_BETA);
        cf_init(&cf, CF_ALPHA, DT_S);

        angles_t ang_a, ang_b;
        tilt_step(&tilt, &s, &ang_a);
        cf_step(&cf, &s, &ang_b);

        float ha, va, hb, vb;
        pick_hv(ALGO_A, &ang_a, &ha, &va);
        pick_hv(ALGO_B, &ang_b, &hb, &vb);
        map_recenter(&map[ALGO_A], ha, va);
        map_recenter(&map[ALGO_B], hb, vb);
        last_h = (active_algo == ALGO_A) ? ha : hb;
        last_v = (active_algo == ALGO_A) ? va : vb;

        power_init();
        update_algo_led();
        reset_all_profiles();
        state = STATE_ACTIVE;

        printf("I,calib,ok\n");
        print_bias();
        printf("I,algo,%c\n", (active_algo == ALGO_B) ? 'B' : 'A');
    } else if (st == CALIB_FAILED) {
        printf("I,calib,fail\n");
        calib_fail_blink = IMU_ODR_HZ / 2u;    /* Fast blink for 0.5 s */
        calib_start(&calib, CALIB_SAMPLES, CALIB_MAX_STD_DPS);
    }

    handle_commands();
    link_flush();
}

/*
 * Run one sample while in STATE_ACTIVE: convert raw readings, execute either
 * the active algorithm (normal mode) or both (log mode), map to screen coords,
 * service buttons/commands, transmit the frame, and check the 5 s idle timer.
 */
static void step_active(const imu_raw_t *raw, uint32_t gap, uint32_t t_busy_start) {
    sample_t s;
    sample_from_raw(raw->g, raw->a, gyro_bias, &s);

    angles_t ang_a = {0};
    angles_t ang_b = {0};
    int16_t  x = 0;
    int16_t  y = 0;

    if (log_mode) {
        /* Compare/validation mode: run both algorithms on the exact same sample. */
        PROF_BEGIN(t_a);
        tilt_step(&tilt, &s, &ang_a);
        PROF_END(t_a, prof_algo_a);

        PROF_BEGIN(t_b);
        cf_step(&cf, &s, &ang_b);
        PROF_END(t_b, prof_algo_b);

        pick_hv(active_algo, (active_algo == ALGO_A) ? &ang_a : &ang_b, &last_h, &last_v);

        PROF_BEGIN(t_fmt);
        send_log_line(seq, raw, &ang_a, &ang_b);
        PROF_END(t_fmt, prof_fmt);
    } else {
        /* Normal pointing mode: run ONLY the selected algorithm for fair energy. */
        const angles_t *chosen;
        if (active_algo == ALGO_A) {
#if PROF_IRQ_LOCK
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
#endif
            PROF_BEGIN(t_a);
            tilt_step(&tilt, &s, &ang_a);
            PROF_END(t_a, prof_algo_a);
#if PROF_IRQ_LOCK
            __set_PRIMASK(primask);
#endif
            chosen = &ang_a;
        } else {
#if PROF_IRQ_LOCK
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
#endif
            PROF_BEGIN(t_b);
            cf_step(&cf, &s, &ang_b);
            PROF_END(t_b, prof_algo_b);
#if PROF_IRQ_LOCK
            __set_PRIMASK(primask);
#endif
            chosen = &ang_b;
        }

        pick_hv(active_algo, chosen, &last_h, &last_v);

        PROF_BEGIN(t_map);
        map_apply(&map[active_algo], last_h, last_v, &x, &y);
        PROF_END(t_map, prof_map);

        uint8_t flags = 0u;
        if (laser_on)              flags |= FLAG_LASER_ON;
        if (active_algo == ALGO_B) flags |= FLAG_ALGO_B;
        if (gap > 0u)              flags |= FLAG_MISSED;

        PROF_BEGIN(t_fmt);
        send_pointer_line(seq, x, y, flags);
        PROF_END(t_fmt, prof_fmt);
    }

    handle_buttons(buttons_poll());
    handle_commands();

    PROF_BEGIN(t_tx);
    link_flush();
    PROF_END(t_tx, prof_tx);

    seq = (seq + 1u) % 1000u;

    /* Auto-sleep only in normal mode so 30 s / 120 s static validation logs
     * (V1, V5) in log mode are not interrupted after 5 seconds. */
    if (state == STATE_ACTIVE && !log_mode && power_idle_update(&s)) {
        state = STATE_STOP2;
    }

    PROF_END(t_busy_start, prof_busy);
}

/*
 * Execute Stop 2 deep sleep and resynchronize cleanly upon INT2 motion wake:
 * discard gyro settle samples, re-anchor both filters from gravity, recenter
 * both maps (since yaw was not tracked during sleep), and keep the stored bias.
 */
static void step_stop2(void) {
    uint32_t wake_cycles = 0u;
    power_enter_stop2(&wake_cycles);

    discard_settle_samples(&wake_cycles);

    /* Grab one fresh sample to anchor filters and recenter both maps (R6). */
    wait_for_sample(last_count);
    uint32_t t0 = prof_now();
    last_count = imu_drdy_count;

    imu_raw_t raw;
    imu_read_raw(&raw);

    sample_t s;
    sample_from_raw(raw.g, raw.a, gyro_bias, &s);

    angles_t ang_a, ang_b;
    tilt_init(&tilt, TILT_BETA);
    tilt_step(&tilt, &s, &ang_a);

    cf_reset_from_accel(&cf, &s);
    ang_b.roll_deg  = cf.roll;
    ang_b.pitch_deg = cf.pitch;
    ang_b.yaw_deg   = cf.yaw;

    float ha, va, hb, vb;
    pick_hv(ALGO_A, &ang_a, &ha, &va);
    pick_hv(ALGO_B, &ang_b, &hb, &vb);
    map_recenter(&map[ALGO_A], ha, va);
    map_recenter(&map[ALGO_B], hb, vb);
    last_h = (active_algo == ALGO_A) ? ha : hb;
    last_v = (active_algo == ALGO_A) ? va : vb;

    buttons_init();
    power_init();
    update_algo_led();
    HAL_GPIO_WritePin(LED2_GPIO_Port, LED2_Pin, GPIO_PIN_RESET);

    uint32_t dt = prof_now() - t0;
    wake_cycles += (dt > prof_overhead) ? (dt - prof_overhead) : 0u;
    prof_add(&prof_wake, wake_cycles);

    state = STATE_ACTIVE;
}

/*
 * One-time firmware initialization called from main.c after CubeMX peripheral
 * init. Brings up DWT profiling, serial link, buttons, IMU, filters, and maps,
 * discards startup settle samples, and starts the 1 s gyro calibration.
 */
void app_init(void) {
    HAL_DBGMCU_EnableDBGStopMode();

    prof_enable();
    prof_calibrate();
    link_init();
    buttons_init();
    power_init();

    printf("I,boot\n");
    link_drain();

    if (imu_init() != 0) {
        printf("E,imu,init,0\n");
        link_drain();
        Error_Handler();
    }
    printf("I,imu,ok\n");
    link_drain();

    active_algo  = ALGO_A;
    laser_on     = true;
    log_mode     = false;
    seq          = 0u;
    missed       = 0u;
    gyro_bias[0] = 0.0f;
    gyro_bias[1] = 0.0f;
    gyro_bias[2] = 0.0f;

    tilt_init(&tilt, TILT_BETA);
    cf_init(&cf, CF_ALPHA, DT_S);
    map_init(&map[ALGO_A], MAP_FULL_H_DEG, MAP_FULL_V_DEG,
             MAP_SIGN_H_A, MAP_SIGN_V, MAP_RANGE);
    map_init(&map[ALGO_B], MAP_FULL_H_DEG, MAP_FULL_V_DEG,
             MAP_SIGN_H_B, MAP_SIGN_V, MAP_RANGE);
    update_algo_led();

    discard_settle_samples(NULL);
    start_calibration();
}

/*
 * Single iteration of the main loop (R8), invoked continuously by main.c.
 * In STATE_STOP2 it blocks in deep sleep until motion wakes the board; in
 * STATE_CALIBRATE and STATE_ACTIVE it sleeps in WFI until the next 120 Hz
 * INT1 pulse, reads the IMU over SPI2, and dispatches the state handler.
 */
void app_loop(void) {
    if (state == STATE_STOP2) {
        step_stop2();
        return;
    }

    wait_for_sample(last_count);
    PROF_BEGIN(t_busy);

    uint32_t now = imu_drdy_count;
    uint32_t gap = now - last_count - 1u;
    last_count = now;
    if (gap > 0u) {
        missed += gap;
    }

    imu_raw_t raw;
    PROF_BEGIN(t_spi);
    imu_read_raw(&raw);
    PROF_END(t_spi, prof_spi);

    if (state == STATE_CALIBRATE) {
        step_calibrate(&raw);
    } else {
        step_active(&raw, gap, t_busy);
    }
}
