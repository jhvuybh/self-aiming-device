/**
 * @file    main.h
 * @brief   Car subsystem main header
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#ifndef CAR_MAIN_H
#define CAR_MAIN_H

#include <stdint.h>
#include <stdbool.h>
#include "../shared/types.h"

/* --- System state machine --- */
typedef enum {
    SYS_STATE_INIT = 0,         /* System initializing */
    SYS_STATE_CALIBRATE,        /* Sensor calibration */
    SYS_STATE_SET_LAPS,         /* Setting target lap count */
    SYS_STATE_READY,            /* Ready to start */
    SYS_STATE_RUNNING,          /* Line following in progress */
    SYS_STATE_COMPLETE,         /* All laps completed */
    SYS_STATE_ERROR             /* Error state */
} SystemState_t;

/* --- Main system context --- */
typedef struct {
    SystemState_t state;        /* Current system state */
    int           target_laps;  /* Target lap count (1-5) */
    uint32_t      start_time_ms;/* Run start timestamp */
    uint32_t      lap_start_ms; /* Current lap start time */
    float         lap_time;     /* Last lap time (seconds) */
    bool          laser_on;     /* Laser enable state */
} SystemContext_t;

/* System tick counter (1ms, updated by SysTick ISR) */
extern volatile uint32_t system_tick_ms;

/*
 * Delay for specified milliseconds (blocking).
 */
void delay_ms(uint32_t ms);

/*
 * Get elapsed time since system start (in seconds).
 */
float get_elapsed_time_s(void);

/*
 * Initialize all hardware peripherals and data structures.
 */
void system_init(void);

#endif /* CAR_MAIN_H */
