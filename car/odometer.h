/**
 * @file    odometer.h
 * @brief   Odometer for mileage calculation and lap detection
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#ifndef CAR_ODOMETER_H
#define CAR_ODOMETER_H

#include <stdint.h>
#include <stdbool.h>
#include "../shared/types.h"

typedef struct {
    int32_t  left_ticks;        /* Left encoder cumulative count */
    int32_t  right_ticks;       /* Right encoder cumulative count */
    float    left_dist;         /* Left wheel distance (cm) */
    float    right_dist;        /* Right wheel distance (cm) */
    float    total_dist;        /* Average distance (cm) */
    int      lap_count;         /* Completed lap count */
    float    lap_progress;      /* Current lap progress (0.0 ~ 1.0) */
    int      corner_detect;     /* Corner detection counter (0-3 per lap) */
    int      corner_cooldown;   /* Cooldown timer (ms) */
    float    prev_position;     /* Previous IR position for corner detection */
    float    velocity;          /* Current velocity (cm/s) */
} Odometer_t;

/*
 * Initialize odometer.
 */
void odometer_init(Odometer_t *odom);

/*
 * Update odometer using encoder ticks.
 * Called at ~100Hz.
 * Returns current lap_count.
 */
int odometer_update(Odometer_t *odom, int32_t left_ticks, int32_t right_ticks, float dt);

/*
 * Detect corner passing using IR position error abrupt change.
 * Call this alongside ir_sensor_calc_position().
 * position_error: current IR position deviation.
 */
bool odometer_detect_corner(Odometer_t *odom, float position_error, float dt_ms);

/*
 * Get current car state for transmission to aiming module.
 */
void odometer_get_car_state(Odometer_t *odom, CarState_t *state);

/*
 * Reset odometer (new run).
 */
void odometer_reset(Odometer_t *odom);

/*
 * Check if target lap count has been reached.
 */
bool odometer_laps_complete(Odometer_t *odom, int target_laps);

#endif /* CAR_ODOMETER_H */
