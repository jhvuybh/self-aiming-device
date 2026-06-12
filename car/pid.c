/**
 * @file    pid.c
 * @brief   PID controller implementation
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "pid.h"

/* =========================================================================
 * Position PD Controller
 * ========================================================================= */

void position_pd_init(PositionPD_t *pd, float Kp, float Kd, float output_limit) {
    pd->Kp = Kp;
    pd->Kd = Kd;
    pd->prev_err = 0.0f;
    pd->output = 0.0f;
    pd->output_limit = output_limit;
}

float position_pd_update(PositionPD_t *pd, float error, float dt) {
    /*
     * PD control law:
     *   output = Kp * error + Kd * (error - prev_error) / dt
     *
     * Derivative term acts as damping, reducing overshoot.
     * No integral term to avoid windup on curves.
     */
    float derivative = (dt > 0.0f) ? (error - pd->prev_err) / dt : 0.0f;
    pd->prev_err = error;

    pd->output = pd->Kp * error + pd->Kd * derivative;

    /* Output clamping */
    if (pd->output > pd->output_limit) {
        pd->output = pd->output_limit;
    } else if (pd->output < -pd->output_limit) {
        pd->output = -pd->output_limit;
    }

    return pd->output;
}

void position_pd_reset(PositionPD_t *pd) {
    pd->prev_err = 0.0f;
    pd->output = 0.0f;
}

/* =========================================================================
 * Speed PID Controller
 * ========================================================================= */

void speed_pid_init(SpeedPID_t *pid, float Kp, float Ki, float Kd,
                    float integral_limit, float output_limit) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->integral = 0.0f;
    pid->integral_limit = integral_limit;
    pid->prev_err = 0.0f;
    pid->output = 0.0f;
    pid->output_limit = output_limit;
}

float speed_pid_update(SpeedPID_t *pid, float target, float actual, float dt) {
    float error = target - actual;

    /*
     * Integral separation: only accumulate integral when error is small.
     * This prevents integral windup during large transients (startup, hard braking).
     */
    if (fabsf(error) < 50.0f) {
        pid->integral += error * dt;

        /* Anti-windup clamping */
        if (pid->integral > pid->integral_limit) {
            pid->integral = pid->integral_limit;
        } else if (pid->integral < -pid->integral_limit) {
            pid->integral = -pid->integral_limit;
        }
    } else {
        /* Large error: freeze integral to prevent windup */
        pid->integral *= 0.95f; /* Gradual decay */
    }

    float derivative = (dt > 0.0f) ? (error - pid->prev_err) / dt : 0.0f;
    pid->prev_err = error;

    pid->output = pid->Kp * error
                + pid->Ki * pid->integral
                + pid->Kd * derivative;

    /* Output clamping */
    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }

    return pid->output;
}

void speed_pid_reset(SpeedPID_t *pid) {
    pid->integral = 0.0f;
    pid->prev_err = 0.0f;
    pid->output = 0.0f;
}

/* =========================================================================
 * Sync PID Controller
 * ========================================================================= */

void sync_pid_init(SyncPID_t *pid, float Kp, float Ki, float Kd,
                   float integral_limit, float output_limit) {
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->integral = 0.0f;
    pid->integral_limit = integral_limit;
    pid->prev_err = 0.0f;
    pid->output = 0.0f;
    pid->output_limit = output_limit;
}

float sync_pid_update(SyncPID_t *pid, float error, float dt) {
    /*
     * Sync PID for circle drawing phase tracking.
     * error is in range [-0.5, +0.5] (half-lap maximum).
     */
    pid->integral += error * dt;

    /* Anti-windup */
    if (pid->integral > pid->integral_limit) {
        pid->integral = pid->integral_limit;
    } else if (pid->integral < -pid->integral_limit) {
        pid->integral = -pid->integral_limit;
    }

    float derivative = (dt > 0.0f) ? (error - pid->prev_err) / dt : 0.0f;
    pid->prev_err = error;

    pid->output = pid->Kp * error
                + pid->Ki * pid->integral
                + pid->Kd * derivative;

    /* Output clamping */
    if (pid->output > pid->output_limit) {
        pid->output = pid->output_limit;
    } else if (pid->output < -pid->output_limit) {
        pid->output = -pid->output_limit;
    }

    return pid->output;
}

void sync_pid_reset(SyncPID_t *pid) {
    pid->integral = 0.0f;
    pid->prev_err = 0.0f;
    pid->output = 0.0f;
}
