/*
 * replay.c -- Host PC test harness that runs the actual STM32 algorithm C files.
 *
 * Compiles natively on the PC with gcc alongside tilt.c, compfilter.c,
 * mapping.c, and calib.c (proving they contain zero STM32 HAL dependencies).
 *
 * Supports two modes:
 *   1. Replay mode (default): reads CSV lines "gx,gy,gz,ax,ay,az" (raw int16
 *      LSB) from stdin, optionally subtracts gyro bias passed as CLI arguments
 *      (bx by bz in dps), runs tilt_step() and cf_step() with the exact
 *      parameters from config.h, and prints "rollA,pitchA,rollB,pitchB,yawB"
 *      to stdout with 6 decimal places.
 *   2. Unit-test mode ("--unit-tests"): exercises mapping.c (gains, signs,
 *      recentering, float clamping against int16 overflow) and calib.c
 *      (Welford mean/std acceptance and motion rejection) directly in C.
 */

#include "algo_types.h"
#include "calib.h"
#include "compfilter.h"
#include "config.h"
#include "mapping.h"
#include "tilt.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * Verify mapping.c edge cases: linear gain scaling, axis sign inversion,
 * recentering offsets, and float-domain clamping before int16_t conversion.
 * Returns 0 if all checks pass, 1 on failure.
 */
static int test_mapping(void) {
    map_t m;
    int16_t x = 0, y = 0;

    map_init(&m, 20.0f, 12.0f, +1, -1, 1000);

    /* Origin and half-scale checks. */
    map_apply(&m, 0.0f, 0.0f, &x, &y);
    if (x != 0 || y != 0) {
        fprintf(stderr, "FAIL mapping origin: got (%d, %d)\n", x, y);
        return 1;
    }

    map_apply(&m, 10.0f, 6.0f, &x, &y);
    if (x != 500 || y != -500) {
        fprintf(stderr, "FAIL mapping half-scale: got (%d, %d)\n", x, y);
        return 1;
    }

    /* Recentering check: (10, -6) becomes (0, 0). */
    map_recenter(&m, 10.0f, -6.0f);
    map_apply(&m, 10.0f, -6.0f, &x, &y);
    if (x != 0 || y != 0) {
        fprintf(stderr, "FAIL mapping recenter: got (%d, %d)\n", x, y);
        return 1;
    }

    /* Extreme angle check: must clamp cleanly without int16_t overflow. */
    map_apply(&m, 100000.0f, -100000.0f, &x, &y);
    if (x != 1000 || y != 1000) {
        fprintf(stderr, "FAIL mapping extreme clamp: got (%d, %d)\n", x, y);
        return 1;
    }

    map_apply(&m, -100000.0f, 100000.0f, &x, &y);
    if (x != -1000 || y != -1000) {
        fprintf(stderr, "FAIL mapping negative extreme clamp: got (%d, %d)\n", x, y);
        return 1;
    }

    return 0;
}

/*
 * Verify calib.c Welford statistics on both a quiet constant-offset signal
 * (must return CALIB_DONE with accurate mean and std) and a moving signal
 * (must return CALIB_FAILED). Returns 0 if all checks pass, 1 on failure.
 */
static int test_calib(void) {
    calib_t c;
    float bias[3] = {0}, std[3] = {0};

    /* Quiet signal centered at (+0.40, -0.25, +0.15) dps with tiny +-0.02 ripple. */
    calib_start(&c, 120u, 0.25f);
    calib_status_t st = CALIB_BUSY;
    for (uint32_t i = 0u; i < 120u; i++) {
        float ripple = (i & 1u) ? 0.02f : -0.02f;
        float g[3] = {0.40f + ripple, -0.25f + ripple, 0.15f - ripple};
        st = calib_add(&c, g);
        if (i < 119u && st != CALIB_BUSY) {
            fprintf(stderr, "FAIL calib finished early at i=%u\n", (unsigned)i);
            return 1;
        }
    }
    if (st != CALIB_DONE) {
        fprintf(stderr, "FAIL calib quiet signal did not return CALIB_DONE\n");
        return 1;
    }

    calib_result(&c, bias, std);
    if (fabsf(bias[0] - 0.40f) > 1e-4f ||
        fabsf(bias[1] + 0.25f) > 1e-4f ||
        fabsf(bias[2] - 0.15f) > 1e-4f ||
        fabsf(std[0] - 0.020084f) > 1e-3f) {
        fprintf(stderr, "FAIL calib stats: bias=(%.5f,%.5f,%.5f) std0=%.5f\n",
                bias[0], bias[1], bias[2], std[0]);
        return 1;
    }

    /* Moving signal (large +-5 dps oscillation on Z) must be rejected. */
    calib_start(&c, 120u, 0.25f);
    for (uint32_t i = 0u; i < 120u; i++) {
        float g[3] = {0.1f, 0.1f, (i < 60u) ? 5.0f : -5.0f};
        st = calib_add(&c, g);
    }
    if (st != CALIB_FAILED) {
        fprintf(stderr, "FAIL calib moving signal was not rejected\n");
        return 1;
    }

    return 0;
}

/*
 * Entry point: either runs unit tests ("--unit-tests") or streams raw IMU CSV
 * samples from stdin through tilt_step() and cf_step() to stdout.
 */
int main(int argc, char **argv) {
    if (argc >= 2 && strcmp(argv[1], "--unit-tests") == 0) {
        if (test_mapping() != 0 || test_calib() != 0) {
            return 1;
        }
        printf("UNIT_TESTS_OK\n");
        return 0;
    }

    float bias[3] = {0.0f, 0.0f, 0.0f};
    if (argc >= 4) {
        bias[0] = (float)atof(argv[1]);
        bias[1] = (float)atof(argv[2]);
        bias[2] = (float)atof(argv[3]);
    }

    tilt_t tilt;
    cf_t cf;
    tilt_init(&tilt, TILT_BETA);
    cf_init(&cf, CF_ALPHA, DT_S);

    char line[256];
    while (fgets(line, sizeof(line), stdin) != NULL) {
        int gx, gy, gz, ax, ay, az;
        if (sscanf(line, "%d,%d,%d,%d,%d,%d", &gx, &gy, &gz, &ax, &ay, &az) != 6) {
            continue;
        }

        int16_t g_raw[3] = {(int16_t)gx, (int16_t)gy, (int16_t)gz};
        int16_t a_raw[3] = {(int16_t)ax, (int16_t)ay, (int16_t)az};

        sample_t s;
        sample_from_raw(g_raw, a_raw, bias, &s);

        angles_t ang_a, ang_b;
        tilt_step(&tilt, &s, &ang_a);
        cf_step(&cf, &s, &ang_b);

        printf("%.6f,%.6f,%.6f,%.6f,%.6f\n",
               ang_a.roll_deg, ang_a.pitch_deg,
               ang_b.roll_deg, ang_b.pitch_deg, ang_b.yaw_deg);
    }

    return 0;
}
