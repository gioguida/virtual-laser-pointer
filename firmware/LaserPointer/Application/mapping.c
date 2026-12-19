/*
 * mapping.c -- Linear angle-to-screen coordinate conversion with safe clamping.
 *
 * Turns signed horizontal and vertical pointing angles (in degrees) into
 * resolution-independent integers in [-range, +range]:
 *     x = clip(gain_h * (h_deg - h0), -range, +range)
 *     y = clip(gain_v * (v_deg - v0), -range, +range)
 *
 * Clamping happens in float before rounding and casting to int16_t so large
 * accumulated yaw angles (e.g., spinning the board 360+ deg) can never overflow
 * int16_t and wrap the pointer dot to the opposite side of the screen.
 */

#include "mapping.h"

/*
 * Clamp a floating-point coordinate to [-lim, +lim] and round to the nearest
 * 16-bit signed integer. Clamping in float prevents int16_t wrap-around.
 */
static int16_t clamp_round(float v, int16_t lim) {
    float flim = (float)lim;
    if (v > flim) {
        return lim;
    }
    if (v < -flim) {
        return (int16_t)(-lim);
    }
    return (int16_t)(v >= 0.0f ? v + 0.5f : v - 0.5f);
}

/*
 * Precompute signed linear gains [units/deg] from the half-screen angular
 * spans (full_h_deg, full_v_deg) and reset the screen center to (0, 0).
 */
void map_init(map_t *m, float full_h_deg, float full_v_deg,
              int sign_h, int sign_v, int16_t range) {
    m->gain_h = (float)sign_h * ((float)range / full_h_deg);
    m->gain_v = (float)sign_v * ((float)range / full_v_deg);
    m->h0     = 0.0f;
    m->v0     = 0.0f;
    m->range  = range;
}

/*
 * Set the current pointing angles as the origin (0, 0) of the screen.
 * Called when the user presses BTN_UP / 'r' or after waking from Stop 2.
 */
void map_recenter(map_t *m, float h_deg, float v_deg) {
    m->h0 = h_deg;
    m->v0 = v_deg;
}

/*
 * Convert horizontal and vertical angles [deg] into clamped screen coordinates
 * in [-m->range, +m->range] (+x right, +y up).
 */
void map_apply(const map_t *m, float h_deg, float v_deg, int16_t *x, int16_t *y) {
    float fx = m->gain_h * (h_deg - m->h0);
    float fy = m->gain_v * (v_deg - m->v0);
    *x = clamp_round(fx, m->range);
    *y = clamp_round(fy, m->range);
}
