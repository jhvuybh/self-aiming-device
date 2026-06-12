/**
 * @file    motor.c
 * @brief   DC motor control implementation using TB6612FNG
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "motor.h"

/* --- MSPM0G3507 Timer0 PWM registers --- */
#define TIM0_BASE       0x40010800UL
#define TIM0_CCR0_OFFSET 0x10  /* Channel 0 compare/capture */
#define TIM0_CCR1_OFFSET 0x14  /* Channel 1 compare/capture */

#define TIM0_CCR0   (*(volatile uint16_t *)(TIM0_BASE + TIM0_CCR0_OFFSET))
#define TIM0_CCR1   (*(volatile uint16_t *)(TIM0_BASE + TIM0_CCR1_OFFSET))

/* PWM parameters */
#define PWM_PERIOD      1000    /* PWM period in timer counts */
#define PWM_DUTY_MAX    1000    /* Maximum duty cycle */

/* Speed-to-PWM conversion factor (calibrated) */
#define SPEED_TO_PWM    10.0f   /* PWM units per cm/s */

/*
 * GPIO pin definitions (conceptual — replace with actual GPIO macros).
 * MSPM0G3507 port registers:
 *   PA4: DIR_LEFT   (GPIO output)
 *   PA5: DIR_RIGHT  (GPIO output)
 */
/* Port A output register */
#define GPIOA_DOUT_BASE 0x42080000UL
#define GPIOA_DOUT      (*(volatile uint16_t *)(GPIOA_DOUT_BASE))

#define DIR_LEFT_MASK   (1 << 4)
#define DIR_RIGHT_MASK  (1 << 5)

static inline void gpio_set_left_dir(bool forward) {
    if (forward)
        GPIOA_DOUT &= ~DIR_LEFT_MASK;  /* Low = forward */
    else
        GPIOA_DOUT |= DIR_LEFT_MASK;   /* High = reverse */
}

static inline void gpio_set_right_dir(bool forward) {
    if (forward)
        GPIOA_DOUT &= ~DIR_RIGHT_MASK; /* Low = forward */
    else
        GPIOA_DOUT |= DIR_RIGHT_MASK;  /* High = reverse */
}

void motor_init(MotorCtrl_t *motor) {
    motor->left_pwm = 0;
    motor->right_pwm = 0;
    motor->base_speed = 0.0f;
    motor->enabled = false;

    /*
     * Hardware PWM initialization on MSPM0G3507 (conceptual):
     *
     * TIM0 configuration (PWM mode, 2 channels):
     * 1. Enable TIM0 clock in PSCM
     * 2. Set prescaler for desired PWM frequency:
     *    f_pwm = f_clk / (prescaler * period)
     *    e.g., 80MHz / (8 * 1000) = 10kHz
     * 3. Configure channels in edge-aligned PWM mode:
     *    - TIM0_CH1 (PA6): Left motor PWM
     *    - TIM0_CH2 (PA7): Right motor PWM
     * 4. Set initial duty cycle to 0
     * 5. Configure GPIO direction pins:
     *    - PA4: output, push-pull (left direction)
     *    - PA5: output, push-pull (right direction)
     * 6. Start timer
     *
     * With TI DriverLib:
     *   DL_Timer_initPWMMode(TIM0, ...);
     *   DL_Timer_setPeriod(TIM0, PWM_PERIOD);
     *   DL_Timer_setDutyCycle(TIM0, DL_TIMER_CH_0, 0);
     *   DL_Timer_setDutyCycle(TIM0, DL_TIMER_CH_1, 0);
     *   DL_Timer_start(TIM0);
     *   DL_GPIO_initDigitalOutput(GPIOA, DL_GPIO_PIN_4);
     *   DL_GPIO_initDigitalOutput(GPIOA, DL_GPIO_PIN_5);
     */
}

void motor_set_pwm(Motor_t motor, int16_t pwm) {
    uint16_t duty;
    bool forward;

    if (pwm >= 0) {
        forward = true;
        duty = (uint16_t)pwm;
        if (duty > PWM_DUTY_MAX) duty = PWM_DUTY_MAX;
    } else {
        forward = false;
        duty = (uint16_t)(-pwm);
        if (duty > PWM_DUTY_MAX) duty = PWM_DUTY_MAX;
    }

    if (motor == MOTOR_LEFT) {
        gpio_set_left_dir(forward);
        TIM0_CCR0 = duty;  /* Channel 1 duty cycle */
    } else {
        gpio_set_right_dir(forward);
        TIM0_CCR1 = duty;  /* Channel 2 duty cycle */
    }
}

void motor_diff_drive(MotorCtrl_t *motor, float base_speed, float steer_comp) {
    float left_raw  = base_speed - steer_comp;
    float right_raw = base_speed + steer_comp;

    /* Clamp to valid PWM range */
    if (left_raw > (float)PWM_MAX)   left_raw  = (float)PWM_MAX;
    if (left_raw < (float)-PWM_MAX)  left_raw  = (float)-PWM_MAX;
    if (right_raw > (float)PWM_MAX)  right_raw = (float)PWM_MAX;
    if (right_raw < (float)-PWM_MAX) right_raw = (float)-PWM_MAX;

    motor->left_pwm  = (int16_t)left_raw;
    motor->right_pwm = (int16_t)right_raw;

    if (motor->enabled) {
        motor_set_pwm(MOTOR_LEFT,  motor->left_pwm);
        motor_set_pwm(MOTOR_RIGHT, motor->right_pwm);
    }
}

void motor_set_speed(MotorCtrl_t *motor, float speed_cm_s) {
    /*
     * Convert linear speed (cm/s) to PWM value.
     * Requires calibration: measure actual speed vs PWM to build a mapping.
     *
     * Assuming linear relationship for initial implementation:
     *   PWM = speed * SPEED_TO_PWM
     *
     * In practice, a lookup table or calibrated linear fit should be used
     * to account for motor nonlinearity at low speeds.
     */
    motor->base_speed = speed_cm_s;
}

void motor_brake(MotorCtrl_t *motor) {
    /*
     * Brake mode: both motor terminals shorted to ground.
     * TB6612FNG: IN1=IN2=LOW → brake (or both HIGH depending on configuration).
     */
    motor_set_pwm(MOTOR_LEFT, 0);
    motor_set_pwm(MOTOR_RIGHT, 0);

    /* Set both direction pins low for brake (or configure brake mode) */
    gpio_set_left_dir(false);
    gpio_set_right_dir(false);

    motor->left_pwm = 0;
    motor->right_pwm = 0;
}

void motor_stop(MotorCtrl_t *motor) {
    motor_set_pwm(MOTOR_LEFT, 0);
    motor_set_pwm(MOTOR_RIGHT, 0);
    motor->left_pwm = 0;
    motor->right_pwm = 0;
}

void motor_enable(MotorCtrl_t *motor, bool enable) {
    motor->enabled = enable;

    if (!enable) {
        /* Disable: stop motors */
        motor_stop(motor);
    }
}
