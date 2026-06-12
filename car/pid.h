/**
 * @file    pid.h
 * @brief   PID controller library for line-following and speed control
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * Implements:
 *   - Position PD controller (outer loop, line following)
 *   - Speed PID controller (inner loop, motor velocity)
 *   - Sync PID controller (circle drawing synchronization)
 */

#ifndef CAR_PID_H
#define CAR_PID_H

#include <stdint.h>
#include <math.h>

/* --- Position PD Controller --- */
/* Used for line-following: converts position error to steering compensation. */

typedef struct {
    float Kp;           /* Proportional gain */
    float Kd;           /* Derivative gain */
    float prev_err;     /* Previous error value */
    float output;       /* Current output */
    float output_limit; /* Output clamping limit */
} PositionPD_t;

/*
 * Initialize position PD controller.
 * Recommended initial params: Kp=1.2, Kd=4.0, limit=500.0
 */
void position_pd_init(PositionPD_t *pd, float Kp, float Kd, float output_limit);

/*
 * Update position PD controller.
 * error: current position error (-1000 to +1000)
 * dt:     time step in seconds (typically 0.001 for 1kHz loop)
 * Returns: steering compensation value (add to right, subtract from left)
 */
float position_pd_update(PositionPD_t *pd, float error, float dt);

/*
 * Reset controller state (clear error history).
 */
void position_pd_reset(PositionPD_t *pd);

/* --- Speed PID Controller --- */
/* Used for motor velocity control: converts speed error to PWM adjustment. */

typedef struct {
    float Kp;               /* Proportional gain */
    float Ki;               /* Integral gain */
    float Kd;               /* Derivative gain */
    float integral;         /* Accumulated integral term */
    float integral_limit;   /* Anti-windup: max integral */
    float prev_err;         /* Previous error */
    float output;           /* Current output */
    float output_limit;     /* Output clamping */
} SpeedPID_t;

/*
 * Initialize speed PID controller.
 * Recommended initial params: Kp=2.5, Ki=0.5, Kd=1.0, i_limit=300, o_limit=1000
 */
void speed_pid_init(SpeedPID_t *pid, float Kp, float Ki, float Kd,
                    float integral_limit, float output_limit);

/*
 * Update speed PID controller with integral separation.
 * target: desired speed (e.g., cm/s)
 * actual: measured speed (from encoders)
 * dt:     time step in seconds
 * Returns: PWM adjustment value
 */
float speed_pid_update(SpeedPID_t *pid, float target, float actual, float dt);

/*
 * Reset controller state (clear integral and error history).
 */
void speed_pid_reset(SpeedPID_t *pid);

/* --- Sync PID Controller --- */
/* Used for circle drawing: keeps drawing phase synchronized with car position. */

typedef struct {
    float Kp;           /* Proportional gain */
    float Ki;           /* Integral gain */
    float Kd;           /* Derivative gain */
    float integral;
    float integral_limit;
    float prev_err;
    float output;       /* Phase rate adjustment (Hz) */
    float output_limit;
} SyncPID_t;

/*
 * Initialize sync PID controller.
 */
void sync_pid_init(SyncPID_t *pid, float Kp, float Ki, float Kd,
                   float integral_limit, float output_limit);

/*
 * Update sync PID.
 * error: phase error (0 to 1, wrapped for circular boundary)
 * dt:    time step
 * Returns: phase rate adjustment (Hz)
 */
float sync_pid_update(SyncPID_t *pid, float error, float dt);

/*
 * Reset sync PID state.
 */
void sync_pid_reset(SyncPID_t *pid);

#endif /* CAR_PID_H */
