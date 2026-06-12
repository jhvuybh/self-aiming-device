/**
 * @file    button.h
 * @brief   Button input handling for user interaction
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#ifndef CAR_BUTTON_H
#define CAR_BUTTON_H

#include <stdint.h>
#include <stdbool.h>

/* --- Button identifiers --- */
typedef enum {
    BUTTON_UP = 0,      /* PB4: Increase lap count */
    BUTTON_DOWN = 1,    /* PB5: Decrease lap count */
    BUTTON_START = 2    /* PB6: Start / Stop */
} Button_t;

/* --- Button event types --- */
typedef enum {
    BTN_EVENT_NONE = 0,
    BTN_EVENT_PRESS,        /* Button just pressed */
    BTN_EVENT_LONG_PRESS,   /* Button held for > 1 second */
    BTN_EVENT_RELEASE       /* Button just released */
} ButtonEvent_t;

/* --- Button state --- */
typedef struct {
    bool     pressed;           /* Current physical state */
    bool     prev_pressed;      /* Previous state for edge detection */
    uint32_t press_time_ms;     /* Time when pressed (for long-press detection) */
    bool     long_press_fired;  /* Whether long-press event already fired */
} ButtonState_t;

/* --- All buttons --- */
typedef struct {
    ButtonState_t up;
    ButtonState_t down;
    ButtonState_t start;
} Buttons_t;

/*
 * Initialize button GPIOs:
 *   PB4: BUTTON_UP (input, internal pull-up)
 *   PB5: BUTTON_DOWN (input, internal pull-up)
 *   PB6: BUTTON_START (input, internal pull-up)
 */
void button_init(Buttons_t *btns);

/*
 * Poll all button states. Call at ~100Hz.
 * Returns the button that generated an event, or BTN_EVENT_NONE.
 * event: output parameter for the event type
 * button: output parameter for which button
 */
void button_poll(Buttons_t *btns, Button_t *button, ButtonEvent_t *event);

/*
 * Get lap count adjustment from button events.
 * Returns: +1 for UP press, -1 for DOWN press, 0 for no change.
 */
int button_get_lap_adjust(Buttons_t *btns);

/*
 * Check if start button was pressed.
 */
bool button_start_pressed(Buttons_t *btns);

#endif /* CAR_BUTTON_H */
