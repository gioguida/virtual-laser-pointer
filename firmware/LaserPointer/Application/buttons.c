/*
 * buttons.c -- Software-debounced, edge-triggered button reader.
 *
 * Samples BTN_UP, BTN_DOWN, and BTN_R (all active-low on the PBL shield) once
 * per 120 Hz loop iteration (~8.33 ms). A level change is accepted into the
 * debounced state only after two consecutive identical readings (~16.7 ms,
 * longer than mechanical contact bounce). Only transitions from released (0)
 * to pressed (1) are reported, preventing repeated triggers while held.
 */

#include "buttons.h"
#include "main.h"

static uint8_t prev_raw;        /* Raw pressed bitmask from the previous sample */
static uint8_t stable_state;    /* Current debounced pressed bitmask            */

/*
 * Read the three button GPIO pins and pack them into an active-high bitmask
 * (1 = pressed, 0 = released). The shield buttons pull the pin LOW when pressed.
 */
static uint8_t read_raw_mask(void) {
    uint8_t mask = 0u;
    if (HAL_GPIO_ReadPin(BTN_UP_GPIO_Port, BTN_UP_Pin) == GPIO_PIN_RESET) {
        mask |= BTN_EVT_UP;
    }
    if (HAL_GPIO_ReadPin(BTN_DOWN_GPIO_Port, BTN_DOWN_Pin) == GPIO_PIN_RESET) {
        mask |= BTN_EVT_DOWN;
    }
    if (HAL_GPIO_ReadPin(BTN_R_GPIO_Port, BTN_R_Pin) == GPIO_PIN_RESET) {
        mask |= BTN_EVT_RIGHT;
    }
    return mask;
}

/*
 * Snapshot the initial pin state at boot so a button already held during reset
 * does not generate a spurious press event on the first sample.
 */
void buttons_init(void) {
    uint8_t now = read_raw_mask();
    prev_raw     = now;
    stable_state = now;
}

/*
 * Update the two-sample debouncer and return a bitmask of buttons that
 * transitioned from released to pressed on this sample.
 */
uint8_t buttons_poll(void) {
    uint8_t raw = read_raw_mask();

    /* Only bits whose raw reading matches the previous sample are considered
     * settled; bits that changed since last sample keep their old stable state. */
    uint8_t same       = (uint8_t)~(raw ^ prev_raw);
    uint8_t new_stable = (uint8_t)((stable_state & ~same) | (raw & same));

    /* Rising edge of press: 0 -> 1 in the debounced state. */
    uint8_t pressed_edges = (uint8_t)(new_stable & ~stable_state);

    prev_raw     = raw;
    stable_state = new_stable;
    return pressed_edges;
}
