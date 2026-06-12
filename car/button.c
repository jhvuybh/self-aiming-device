/**
 * @file    button.c
 * @brief   Button input implementation
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "button.h"

/* GPIO input register bitmasks */
#define BTN_UP_MASK     (1 << 4)  /* PB4 */
#define BTN_DOWN_MASK   (1 << 5)  /* PB5 */
#define BTN_START_MASK  (1 << 6)  /* PB6 */

/* GPIO Port B input register (conceptual) */
#define GPIOB_DIN_BASE  0x420A0000UL
#define GPIOB_DIN       (*(volatile uint16_t *)(GPIOB_DIN_BASE))

/* Long press threshold */
#define LONG_PRESS_MS   1000

/* System tick counter (incremented by SysTick ISR, 1ms resolution) */
extern volatile uint32_t system_tick_ms;

static bool read_button_pin(uint16_t mask) {
    /* Active low (pull-up, button press connects to GND) */
    return (GPIOB_DIN & mask) == 0;
}

void button_init(Buttons_t *btns) {
    btns->up.pressed = false;
    btns->up.prev_pressed = false;
    btns->up.press_time_ms = 0;
    btns->up.long_press_fired = false;

    btns->down.pressed = false;
    btns->down.prev_pressed = false;
    btns->down.press_time_ms = 0;
    btns->down.long_press_fired = false;

    btns->start.pressed = false;
    btns->start.prev_pressed = false;
    btns->start.press_time_ms = 0;
    btns->start.long_press_fired = false;

    /*
     * Configure GPIO (conceptual):
     * DL_GPIO_initDigitalInput(GPIOB, DL_GPIO_PIN_4 | DL_GPIO_PIN_5 | DL_GPIO_PIN_6);
     * DL_GPIO_enablePullUp(GPIOB, DL_GPIO_PIN_4 | DL_GPIO_PIN_5 | DL_GPIO_PIN_6);
     */
}

static void process_button(ButtonState_t *state, uint16_t pin_mask,
                            ButtonEvent_t *out_event) {
    /* Read current state */
    state->prev_pressed = state->pressed;
    state->pressed = read_button_pin(pin_mask);

    *out_event = BTN_EVENT_NONE;

    /* Edge detection: just pressed */
    if (state->pressed && !state->prev_pressed) {
        state->press_time_ms = system_tick_ms;
        state->long_press_fired = false;
        *out_event = BTN_EVENT_PRESS;
        return;
    }

    /* Edge detection: just released */
    if (!state->pressed && state->prev_pressed) {
        *out_event = BTN_EVENT_RELEASE;
        return;
    }

    /* Long press detection */
    if (state->pressed && !state->long_press_fired) {
        if ((system_tick_ms - state->press_time_ms) >= LONG_PRESS_MS) {
            state->long_press_fired = true;
            *out_event = BTN_EVENT_LONG_PRESS;
            return;
        }
    }
}

void button_poll(Buttons_t *btns, Button_t *button, ButtonEvent_t *event) {
    ButtonEvent_t evt;

    /* Check each button */
    process_button(&btns->up, BTN_UP_MASK, &evt);
    if (evt != BTN_EVENT_NONE) {
        *button = BUTTON_UP;
        *event = evt;
        return;
    }

    process_button(&btns->down, BTN_DOWN_MASK, &evt);
    if (evt != BTN_EVENT_NONE) {
        *button = BUTTON_DOWN;
        *event = evt;
        return;
    }

    process_button(&btns->start, BTN_START_MASK, &evt);
    if (evt != BTN_EVENT_NONE) {
        *button = BUTTON_START;
        *event = evt;
        return;
    }

    *event = BTN_EVENT_NONE;
}

int button_get_lap_adjust(Buttons_t *btns) {
    int adjust = 0;

    /* Check for UP press (not long press) */
    if (btns->up.pressed && !btns->up.prev_pressed) {
        adjust = 1;
    }

    /* Check for DOWN press */
    if (btns->down.pressed && !btns->down.prev_pressed) {
        adjust = -1;
    }

    return adjust;
}

bool button_start_pressed(Buttons_t *btns) {
    return btns->start.pressed && !btns->start.prev_pressed;
}
