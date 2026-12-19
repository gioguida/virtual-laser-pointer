/*
 * buttons.h -- Public interface for debounced push-button polling.
 *
 * Polls the three PBL-shield navigation buttons used by the pointer once per
 * 120 Hz IMU sample (D16):
 *   - BTN_UP   (PC13): recenter the active algorithm's screen origin
 *   - BTN_DOWN (PC9):  toggle the virtual laser dot on/off
 *   - BTN_R    (PC1):  switch between Algorithm A (tilt) and Algorithm B (fusion)
 *
 * Returns a bitmask of newly pressed buttons (rising edge of press after
 * two-sample debouncing) so holding a button down triggers its action once.
 */

#ifndef BUTTONS_H
#define BUTTONS_H

#include <stdint.h>

/* Bitmask flags returned by buttons_poll() on the press edge. */
#define BTN_EVT_UP      (1u << 0)   /* Recenter screen origin       */
#define BTN_EVT_DOWN    (1u << 1)   /* Toggle laser dot visibility  */
#define BTN_EVT_RIGHT   (1u << 2)   /* Switch Algorithm A <-> B     */

/* Reset debounce history to match the current physical button state. */
void buttons_init(void);

/* Poll GPIO pins once per sample; returns bitmask of buttons just pressed. */
uint8_t buttons_poll(void);

#endif /* BUTTONS_H */
