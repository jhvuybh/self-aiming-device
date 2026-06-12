/**
 * @file    motor.h
 * @brief   DC motor control interface using TB6612FNG driver
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * TB6612FNG is a dual H-bridge motor driver.
 * Control signals per motor: PWM (speed), DIR (direction).
 *
 * MSPM0G3507 pin mapping:
 *   - PA6 (TIM0_CH1): Left motor PWM
 *   - PA4:            Left motor direction
 *   - PA7 (TIM0_CH2): Right motor PWM
 *   - PA5:            Right motor direction
 */

#ifndef CAR_MOTOR_H
#define CAR_MOTOR_H

#include <stdint.h>
#include <stdbool.h>
#include "../shared/types.h"

/* --- Motor selection --- */
typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT = 1
} Motor_t;

/* --- Motor direction --- */
typedef enum {
    MOTOR_DIR_FORWARD = 0,
    MOTOR_DIR_REVERSE = 1,
    MOTOR_DIR_BRAKE   = 2
} MotorDir_t;

/* --- Motor state structure --- */
typedef struct {
    int16_t left_pwm;       /* Left motor PWM (-1000 to +1000) */
    int16_t right_pwm;      /* Right motor PWM (-1000 to +1000) */
    float   base_speed;     /* Target base speed (cm/s) */
    bool    enabled;        /* Motors enabled flag */
} MotorCtrl_t;

/*
 * Initialize motor control subsystem.
 * Configures TIM0 PWM outputs and GPIO direction pins.
 */
void motor_init(MotorCtrl_t *motor);

/*
 * Set motor duty cycle and direction.
 * pwm: -1000 (full reverse) to +1000 (full forward), 0 = stop
 */
void motor_set_pwm(Motor_t motor, int16_t pwm);

/*
 * Compute differential drive PWM values from base speed and steering compensation.
 *   left_pwm  = base_speed - steer_comp  (reduce left to turn left)
 *   right_pwm = base_speed + steer_comp  (increase right to turn left)
 *
 * base_speed: base forward speed (in PWM units, typical 300~600)
 * steer_comp: steering compensation from position PD controller
 */
void motor_diff_drive(MotorCtrl_t *motor, float base_speed, float steer_comp);

/*
 * Set raw base speed in engineering units (cm/s).
 * Converts to PWM using calibrated speed-to-PWM mapping.
 */
void motor_set_speed(MotorCtrl_t *motor, float speed_cm_s);

/*
 * Emergency stop: set both motors to brake.
 */
void motor_brake(MotorCtrl_t *motor);

/*
 * Stop both motors (coast).
 */
void motor_stop(MotorCtrl_t *motor);

/*
 * Enable or disable motor outputs.
 */
void motor_enable(MotorCtrl_t *motor, bool enable);

#endif /* CAR_MOTOR_H */
