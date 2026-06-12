/**
 * @file    encoder.c
 * @brief   Motor encoder implementation
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "encoder.h"

/* Timer1 base address (MSPM0G3507) */
#define TIM1_BASE       0x40010000UL

/* Timer1 quadrature encoder mode register offsets */
#define TIM1_CTR_OFFSET     0x00    /* Counter register */
#define TIM1_CTR2_OFFSET    0x04    /* Secondary counter (right wheel) */

/*
 * MSPM0G3507 has multiple timer instances. Timer1 is configured
 * in quadrature encoder mode with:
 *   - TIM1_CH0 (PB0): Left encoder A phase input
 *   - TIM1_CH1 (PB2): Right encoder A phase input
 *   - TIM1_CH0 complementary (PB1): Left encoder B phase
 *   - TIM1_CH1 complementary (PB3): Right encoder B phase
 */

/* Volatile pointers to timer counter registers */
#define TIM1_CTR    (*(volatile int32_t *)(TIM1_BASE + TIM1_CTR_OFFSET))
#define TIM1_CTR2   (*(volatile int32_t *)(TIM1_BASE + TIM1_CTR2_OFFSET))

/* Speed calculation: stored for fixed-frequency updates */
static uint32_t last_update_us = 0;

void encoder_init(Encoder_t *enc) {
    enc->left_ticks = 0;
    enc->right_ticks = 0;
    enc->left_delta = 0;
    enc->right_delta = 0;
    enc->left_speed = 0.0f;
    enc->right_speed = 0.0f;
    enc->left_dist = 0.0f;
    enc->right_dist = 0.0f;
    enc->avg_speed = 0.0f;

    last_update_us = 0;

    /*
     * Hardware initialization (conceptual):
     *
     * 1. Enable TIM1 clock in PSCM
     * 2. Configure TIM1 in quadrature encoder mode:
     *    - Set capture/compare mode to encoder mode
     *    - Enable both phase inputs (A and B)
     *    - Set counting on both edges (4x resolution)
     * 3. Configure GPIO for PB0-PB3 as timer inputs
     * 4. Start timer
     *
     * With TI DriverLib:
     *   DL_Timer_initCaptureMode(TIM1, ...);
     *   DL_Timer_setEncoderMode(TIM1, DL_TIMER_ENCODER_MODE_X4);
     *   DL_Timer_start(TIM1);
     */
}

void encoder_read_counters(Encoder_t *enc) {
    /*
     * Read hardware up/down counters.
     * In quadrature encoder mode, the timer automatically counts
     * up/down based on phase relationship:
     *   - A leads B: count up (forward)
     *   - B leads A: count down (reverse)
     *
     * 4x encoding multiplies the PPR by 4:
     *   Effective PPR = 11 * 4 = 44 per motor revolution
     *   Output PPR = 44 * 30 = 1320 pulses per output revolution
     */

    int32_t left_count = TIM1_CTR;
    int32_t right_count = TIM1_CTR2;

    /* Calculate delta since last read */
    enc->left_delta = left_count - enc->left_ticks;
    enc->right_delta = right_count - enc->right_ticks;

    enc->left_ticks = left_count;
    enc->right_ticks = right_count;
}

float encoder_update(Encoder_t *enc) {
    /*
     * Get current time in microseconds.
     * In actual implementation, use a hardware timer (e.g., SysTick).
     */
    uint32_t now_us = 0; /* Replace with SysTick or timer read */

    encoder_read_counters(enc);

    float dt = 0.0f;
    if (last_update_us > 0) {
        dt = (float)(now_us - last_update_us) / 1000000.0f;
    }
    last_update_us = now_us;

    if (dt > 0.0f && dt < 1.0f) {
        /*
         * Calculate speeds in cm/s:
         *   speed = (pulses / PPR) * wheel_circumference / dt
         *
         * Note: PPR_PER_REV=330 is for output shaft.
         * With 4x encoding on motor shaft:
         *   Motor shaft effective PPR = 11 * 4 = 48
         *   Output shaft effective PPR = 48 * 30 = 1440
         *
         * Using output shaft PPR:
         *   revolutions = pulses / effective PPR
         *   distance (cm) = revolutions * wheel_circumference
         *   speed (cm/s) = distance / dt
         */
        const float effective_ppr = (float)PPR_PER_REV * 4.0f; /* With 4x encoding */

        enc->left_speed  = ((float)enc->left_delta  / effective_ppr)
                         * WHEEL_CIRCUM / dt;
        enc->right_speed = ((float)enc->right_delta / effective_ppr)
                         * WHEEL_CIRCUM / dt;
    }

    /* Update distances */
    enc->left_dist  = (float)enc->left_ticks  / (PPR_PER_REV * 4.0f) * WHEEL_CIRCUM;
    enc->right_dist = (float)enc->right_ticks / (PPR_PER_REV * 4.0f) * WHEEL_CIRCUM;

    enc->avg_speed = (enc->left_speed + enc->right_speed) / 2.0f;

    return dt;
}

void encoder_reset(Encoder_t *enc) {
    enc->left_ticks = 0;
    enc->right_ticks = 0;
    enc->left_delta = 0;
    enc->right_delta = 0;
    enc->left_speed = 0.0f;
    enc->right_speed = 0.0f;
    enc->left_dist = 0.0f;
    enc->right_dist = 0.0f;
    enc->avg_speed = 0.0f;

    /*
     * Reset hardware counters:
     * TIM1_CTR = 0;
     * TIM1_CTR2 = 0;
     * In actual implementation:
     * DL_Timer_resetCounter(TIM1);
     */
}
