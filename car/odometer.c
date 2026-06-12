/**
 * @file    odometer.c
 * @brief   Odometer implementation
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "odometer.h"

void odometer_init(Odometer_t *odom) {
    odom->left_ticks = 0;
    odom->right_ticks = 0;
    odom->left_dist = 0.0f;
    odom->right_dist = 0.0f;
    odom->total_dist = 0.0f;
    odom->lap_count = 0;
    odom->lap_progress = 0.0f;
    odom->corner_detect = 0;
    odom->corner_cooldown = 0;
    odom->prev_position = 0.0f;
    odom->velocity = 0.0f;
}

int odometer_update(Odometer_t *odom, int32_t left_ticks, int32_t right_ticks,
                    float dt) {
    int32_t prev_left = odom->left_ticks;
    int32_t prev_right = odom->right_ticks;

    odom->left_ticks = left_ticks;
    odom->right_ticks = right_ticks;

    /* Calculate distance from encoder ticks */
    /* effective_ppr = PPR * 4 (quadrature 4x encoding) */
    const float effective_ppr = (float)PPR_PER_REV * 4.0f;

    odom->left_dist  = (float)left_ticks  / effective_ppr * WHEEL_CIRCUM;
    odom->right_dist = (float)right_ticks / effective_ppr * WHEEL_CIRCUM;

    /* Total distance = average of both wheels */
    odom->total_dist = (odom->left_dist + odom->right_dist) / 2.0f;

    /* Velocity */
    if (dt > 0.0f) {
        float delta_left  = (float)(left_ticks - prev_left)  / effective_ppr * WHEEL_CIRCUM;
        float delta_right = (float)(right_ticks - prev_right) / effective_ppr * WHEEL_CIRCUM;
        odom->velocity = ((delta_left + delta_right) / 2.0f) / dt;
    }

    /* Lap counting by distance */
    odom->lap_progress = fmodf(odom->total_dist / LAP_LENGTH, 1.0f);
    int new_lap = (int)(odom->total_dist / LAP_LENGTH);
    odom->lap_count = new_lap;

    return odom->lap_count;
}

bool odometer_detect_corner(Odometer_t *odom, float position_error, float dt_ms) {
    bool corner_found = false;

    /* Update cooldown */
    if (odom->corner_cooldown > 0) {
        odom->corner_cooldown -= (int)dt_ms;
        if (odom->corner_cooldown < 0) odom->corner_cooldown = 0;
    }

    /*
     * Corner detection: when the line turns 90 degrees, the IR position
     * error undergoes a sudden large jump because the line shifts abruptly
     * relative to the sensor array.
     */
    float delta = position_error - odom->prev_position;
    odom->prev_position = position_error;

    if (fabsf(delta) > CORNER_DELTA_THRESH && odom->corner_cooldown == 0) {
        odom->corner_detect++;
        odom->corner_cooldown = CORNER_COOLDOWN_MS;
        corner_found = true;
    }

    /*
     * 4 corners = 1 lap completed.
     * Use corner detection as supplementary / verification of distance-based
     * lap counting for increased accuracy.
     */
    if (odom->corner_detect >= CORNERS_PER_LAP) {
        odom->corner_detect = 0;
        /* Corner-based lap count can be mixed with distance-based
         * for reliable lap detection.
         */
    }

    return corner_found;
}

void odometer_get_car_state(Odometer_t *odom, CarState_t *state) {
    /*
     * Compute world coordinates from odometry.
     *
     * The square track has vertices at:
     *   A(0, 0), B(100, 0), C(100, 100), D(0, 100)  (in cm)
     *
     * This is a simplification. For more accurate positioning,
     * the car heading angle (theta) must be estimated from the
     * differential wheel distances and track geometry.
     *
     * Simplified model: use lap_progress to estimate position along track.
     */

    float progress = odom->lap_progress; /* 0.0 to 1.0 */

    /*
     * Estimate world position along the square track.
     * Each segment is 100cm (TRACK_SIDE_LENGTH).
     * Segment 0: A->B (0-100cm prog 0.0-0.25)
     * Segment 1: B->C (100-200cm, prog 0.25-0.50)
     * Segment 2: C->D (200-300cm, prog 0.50-0.75)
     * Segment 3: D->A (300-400cm, prog 0.75-1.00)
     */
    float seg_progress = progress * 4.0f; /* 0 to 4 */
    int seg = (int)seg_progress;
    float t = seg_progress - (float)seg; /* 0 to 1 within segment */

    if (seg >= 4) seg = 3; /* Clamp */

    switch (seg) {
    case 0: /* A -> B: moving right (+X) */
        state->x = TRACK_SIDE_LENGTH * t;
        state->y = 0.0f;
        state->theta = 0.0f; /* Facing +X */
        break;
    case 1: /* B -> C: moving up (+Y) */
        state->x = TRACK_SIDE_LENGTH;
        state->y = TRACK_SIDE_LENGTH * t;
        state->theta = M_PI / 2.0f; /* Facing +Y */
        break;
    case 2: /* C -> D: moving left (-X) */
        state->x = TRACK_SIDE_LENGTH * (1.0f - t);
        state->y = TRACK_SIDE_LENGTH;
        state->theta = M_PI; /* Facing -X */
        break;
    case 3: /* D -> A: moving down (-Y) */
        state->x = 0.0f;
        state->y = TRACK_SIDE_LENGTH * (1.0f - t);
        state->theta = -M_PI / 2.0f; /* Facing -Y */
        break;
    default:
        state->x = 0.0f;
        state->y = 0.0f;
        state->theta = 0.0f;
        break;
    }

    state->z = 0.0f;
    state->velocity = odom->velocity;
    state->lap_progress = odom->lap_progress;
    state->lap_count = odom->lap_count;
    state->is_moving = (fabsf(odom->velocity) > 1.0f);
}

void odometer_reset(Odometer_t *odom) {
    odom->left_ticks = 0;
    odom->right_ticks = 0;
    odom->left_dist = 0.0f;
    odom->right_dist = 0.0f;
    odom->total_dist = 0.0f;
    odom->lap_count = 0;
    odom->lap_progress = 0.0f;
    odom->corner_detect = 0;
    odom->corner_cooldown = 0;
    odom->prev_position = 0.0f;
    odom->velocity = 0.0f;
}

bool odometer_laps_complete(Odometer_t *odom, int target_laps) {
    return odom->lap_count >= target_laps;
}
