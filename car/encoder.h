/**
 * @file    encoder.h
 * @brief   Motor encoder interface using AS5600 / Hall effect encoders
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * Reads AB-phase quadrature encoder signals from two N20 motors.
 * Encoder resolution: 11 PPR on motor shaft, 1:30 gear ratio -> 330 PPR on output.
 *
 * MSPM0G3507 Timer1 channels used in quadrature encoder mode:
 *   - TIM1_CH0 (PB0): Left encoder A phase
 *   - TIM1_CH1 (PB2): Right encoder A phase
 */

#ifndef CAR_ENCODER_H
#define CAR_ENCODER_H

#include <stdint.h>
#include "../shared/types.h"

/* --- Encoder data structure --- */
typedef struct {
    int32_t  left_ticks;        /* Left wheel cumulative pulse count */
    int32_t  right_ticks;       /* Right wheel cumulative pulse count */
    int32_t  left_delta;        /* Left pulses since last read */
    int32_t  right_delta;       /* Right pulses since last read */
    float    left_speed;        /* Left wheel speed (cm/s) */
    float    right_speed;       /* Right wheel speed (cm/s) */
    float    left_dist;         /* Left wheel distance traveled (cm) */
    float    right_dist;        /* Right wheel distance traveled (cm) */
    float    avg_speed;         /* Average speed (cm/s) */
} Encoder_t;

/*
 * Initialize encoder subsystem.
 * Configures Timer1 in quadrature encoder mode for both channels.
 */
void encoder_init(Encoder_t *enc);

/*
 * Read encoder counters and calculate delta since last read.
 * Should be called at a fixed frequency (e.g., 100Hz).
 * Returns the time delta used for speed calculation (seconds).
 */
float encoder_update(Encoder_t *enc);

/*
 * Get encoder pulse counts directly from timer registers.
 * This is typically called from an ISR or at high frequency.
 */
void encoder_read_counters(Encoder_t *enc);

/*
 * Reset encoder counters to zero (used for odometry reset).
 */
void encoder_reset(Encoder_t *enc);

#endif /* CAR_ENCODER_H */
