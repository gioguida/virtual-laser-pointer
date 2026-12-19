/*
 * mapping.h -- Public interface for mapping angles [deg] to screen coordinates.
 *
 * Converts a horizontal and vertical pointer angle into normalized integer
 * coordinates in [-range, +range] ([-1000, +1000]) relative to a user-set
 * center angle (h0, v0). Keeps one map_t per algorithm in app.c so switching
 * between tilt mode (A) and aiming mode (B) preserves each mode's center.
 *
 * Pure C99 with no HAL dependencies; compiles identically on STM32 and PC.
 */

#ifndef MAPPING_H
#define MAPPING_H

#include <stdint.h>

/* Linear angle-to-screen mapping parameters and stored screen-center angles. */
typedef struct {
    float   gain_h;         /* Signed horizontal scale [units / deg] */
    float   gain_v;         /* Signed vertical scale [units / deg]   */
    float   h0;             /* Horizontal center angle [deg]         */
    float   v0;             /* Vertical center angle [deg]           */
    int16_t range;          /* Output clamp limit (e.g. 1000)        */
} map_t;

/* Configure linear gains, axis signs (+1/-1), and clamp range; zero center. */
void map_init(map_t *m, float full_h_deg, float full_v_deg,
              int sign_h, int sign_v, int16_t range);

/* Store the current (h_deg, v_deg) angles as the screen center (0, 0). */
void map_recenter(map_t *m, float h_deg, float v_deg);

/* Map (h_deg, v_deg) to clamped integer screen coordinates (*x, *y). */
void map_apply(const map_t *m, float h_deg, float v_deg, int16_t *x, int16_t *y);

#endif /* MAPPING_H */
