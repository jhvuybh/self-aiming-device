/**
 * @file    ir_sensor.h
 * @brief   IR sensor array interface for line following
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * Uses 5x TCRT5000 IR reflective sensors arranged in a line.
 * Analog output -> MSPM0 ADC -> normalized grayscale -> position deviation.
 */

#ifndef CAR_IR_SENSOR_H
#define CAR_IR_SENSOR_H

#include <stdint.h>
#include <stdbool.h>
#include "../shared/types.h"

/* --- IR sensor data structure --- */
typedef struct {
    uint16_t raw[IR_NUM];           /* Raw ADC values (0-4095, 12-bit) */
    uint16_t white_ref[IR_NUM];    /* White reference (calibrated) */
    uint16_t black_ref[IR_NUM];    /* Black reference (calibrated) */
    int16_t  normalized[IR_NUM];   /* Normalized value: 0=white, 1000=black */
    float    position;             /* Position deviation (-1000 ~ +1000) */
    bool     line_detected;        /* Whether black line is detected */
    bool     calibrated;           /* Whether calibration is done */
} IR_Sensor_t;

/*
 * Initialize IR sensor subsystem.
 * Configures ADC channels for all 5 sensors.
 */
void ir_sensor_init(IR_Sensor_t *ir);

/*
 * Read raw ADC values from all 5 IR sensors.
 * Call at 1kHz (every 1ms) for best line-following performance.
 */
void ir_sensor_read_raw(IR_Sensor_t *ir);

/*
 * Normalize raw ADC values to 0-1000 range.
 * Uses white/black reference values from calibration.
 *   0   = pure white (off the line)
 *   1000 = pure black (center of the line)
 */
void ir_sensor_normalize(IR_Sensor_t *ir);

/*
 * Calculate position deviation using weighted average method.
 * Returns value in range [-1000, +1000]:
 *   -1000 = line far left
 *       0 = line centered
 *   +1000 = line far right
 *
 * Only sensors above IR_THRESHOLD contribute to the calculation.
 * Weights: [-2.0, -1.0, 0.0, +1.0, +2.0] for sensors [0..4].
 */
float ir_sensor_calc_position(IR_Sensor_t *ir);

/*
 * Perform calibration: record white and black reference values.
 * - Place sensors over white surface, call ir_calibrate_white()
 * - Place sensors over black line, call ir_calibrate_black()
 */
void ir_calibrate_white(IR_Sensor_t *ir);
void ir_calibrate_black(IR_Sensor_t *ir);

/*
 * Check if all sensors see white (car is completely off the line).
 */
bool ir_sensor_all_white(IR_Sensor_t *ir);

/*
 * Check if all sensors see black (car is at a junction / wide mark).
 */
bool ir_sensor_all_black(IR_Sensor_t *ir);

#endif /* CAR_IR_SENSOR_H */
