/**
 * @file    ir_sensor.c
 * @brief   IR sensor array implementation
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "ir_sensor.h"

/* --- MSPM0G3507 hardware register definitions --- */
/* ADC0 base addresses and register offsets */
#define ADC0_BASE           0x40018000UL
#define ADC1_BASE           0x40018400UL

/* ADC register offsets (simplified) */
#define ADC_CTRL0_OFFSET    0x00
#define ADC_CTRL1_OFFSET    0x04
#define ADC_MEMCTRL_OFFSET  0x08
#define ADC_FIFO_OFFSET     0x0C

/* Memory-mapped ADC registers (conceptual) */
#define ADC0_CTRL0    (*(volatile uint32_t *)(ADC0_BASE + ADC_CTRL0_OFFSET))
#define ADC0_CTRL1    (*(volatile uint32_t *)(ADC0_BASE + ADC_CTRL1_OFFSET))
#define ADC0_MEMCTRL  (*(volatile uint32_t *)(ADC0_BASE + ADC_MEMCTRL_OFFSET))
#define ADC0_FIFO     (*(volatile uint32_t *)(ADC0_BASE + ADC_FIFO_OFFSET))

#define ADC1_CTRL0    (*(volatile uint32_t *)(ADC1_BASE + ADC_CTRL0_OFFSET))
#define ADC1_CTRL1    (*(volatile uint32_t *)(ADC1_BASE + ADC_CTRL1_OFFSET))
#define ADC1_MEMCTRL  (*(volatile uint32_t *)(ADC1_BASE + ADC_MEMCTRL_OFFSET))
#define ADC1_FIFO     (*(volatile uint32_t *)(ADC1_BASE + ADC_FIFO_OFFSET))

/* IR sensor ADC channel mapping */
/* Sensors 0-3: ADC0 channels A0-A3 */
/* Sensor 4:    ADC1 channel A0 */
#define IR_ADC_CHANNELS {0, 1, 2, 3, 0}  /* ADC channels */
#define IR_ADC_BASES    {ADC0_BASE, ADC0_BASE, ADC0_BASE, ADC0_BASE, ADC1_BASE}

/* ADC configuration constants */
#define ADC_VREF         3300    /* mV, reference voltage */
#define ADC_RESOLUTION   4096    /* 12-bit ADC */
#define ADC_SAMPLE_COUNT 8       /* Oversampling: average N samples */

void ir_sensor_init(IR_Sensor_t *ir) {
    /* Initialize sensor data structure */
    for (int i = 0; i < IR_NUM; i++) {
        ir->raw[i] = 0;
        ir->white_ref[i] = 3500; /* Default white: high reflectance */
        ir->black_ref[i] = 500;  /* Default black: low reflectance */
        ir->normalized[i] = 0;
    }
    ir->position = 0.0f;
    ir->line_detected = false;
    ir->calibrated = false;

    /*
     * Hardware ADC configuration (MSPM0G3507):
     *
     * 1. Enable ADC0 and ADC1 clocks in PSCM
     * 2. Configure ADC CTL0 register:
     *    - Set sample clock divider for desired sample rate
     *    - Enable multi-channel scan mode
     *    - Set 12-bit resolution, unsigned right-aligned
     * 3. Configure ADC MEMCTL for each channel:
     *    - Set channel select (A0-A3 for ADC0, A0 for ADC1)
     *    - Set averaging mode (8x oversampling)
     *    - Set trigger source (software / timer)
     * 4. Enable ADC
     *
     * Note: Full hardware init depends on the MSPM0 SDK/DriverLib.
     * The code below shows the logical initialization sequence.
     * Replace with actual SDK calls (DL_ADC12_init etc.) in production.
     */

    /*
     * Conceptual initialization (replace with TI DriverLib calls):
     *
     * DL_ADC12_init(ADC0, &adc0_config);
     * DL_ADC12_init(ADC1, &adc1_config);
     * DL_ADC12_configConversionMem(ADC0, ADC_MEM_IDX_0, ADC0_CH_A0, ...);
     * DL_ADC12_configConversionMem(ADC0, ADC_MEM_IDX_1, ADC0_CH_A1, ...);
     * DL_ADC12_configConversionMem(ADC0, ADC_MEM_IDX_2, ADC0_CH_A2, ...);
     * DL_ADC12_configConversionMem(ADC0, ADC_MEM_IDX_3, ADC0_CH_A3, ...);
     * DL_ADC12_configConversionMem(ADC1, ADC_MEM_IDX_0, ADC1_CH_A0, ...);
     * DL_ADC12_enable(ADC0);
     * DL_ADC12_enable(ADC1);
     */
}

void ir_sensor_read_raw(IR_Sensor_t *ir) {
    /*
     * Read from ADC conversion memory registers.
     *
     * MSPM0G3507 ADC12:
     * - ADC0 MEMRES[0] -> sensor 0 (PA0, ADC0_A0)
     * - ADC0 MEMRES[1] -> sensor 1 (PA1, ADC0_A1)
     * - ADC0 MEMRES[2] -> sensor 2 (PA2, ADC0_A2)
     * - ADC0 MEMRES[3] -> sensor 3 (PA3, ADC0_A3)
     * - ADC1 MEMRES[0] -> sensor 4 (PA8, ADC1_A0)
     */

    /*
     * Conceptual (replace with SDK calls):
     * DL_ADC12_startConversion(ADC0);
     * DL_ADC12_startConversion(ADC1);
     * while (!DL_ADC12_getStatus(ADC0) & DL_ADC12_STATUS_CONVERSION_DONE);
     * while (!DL_ADC12_getStatus(ADC1) & DL_ADC12_STATUS_CONVERSION_DONE);
     * ir->raw[0] = DL_ADC12_getMemResult(ADC0, ADC_MEM_IDX_0);
     * ir->raw[1] = DL_ADC12_getMemResult(ADC0, ADC_MEM_IDX_1);
     * ir->raw[2] = DL_ADC12_getMemResult(ADC0, ADC_MEM_IDX_2);
     * ir->raw[3] = DL_ADC12_getMemResult(ADC0, ADC_MEM_IDX_3);
     * ir->raw[4] = DL_ADC12_getMemResult(ADC1, ADC_MEM_IDX_0);
     *
     * In actual implementation, use DMA-triggered continuous conversion
     * at 1kHz sampling rate for minimal CPU overhead.
     */

    /* Placeholder: simulate reading for now */
    for (int i = 0; i < IR_NUM; i++) {
        ir->raw[i] = 2048; /* Mid-scale placeholder */
    }
}

void ir_sensor_normalize(IR_Sensor_t *ir) {
    for (int i = 0; i < IR_NUM; i++) {
        /*
         * Normalize to 0-1000 range:
         *   normalized = (raw - white_ref) / (black_ref - white_ref) * 1000
         *
         * Since black has lower reflectance (lower ADC value),
         * we invert: high value = black line detected.
         */
        int32_t diff_white = (int32_t)ir->white_ref[i] - (int32_t)ir->raw[i];
        int32_t range = (int32_t)ir->white_ref[i] - (int32_t)ir->black_ref[i];

        if (range <= 0) {
            /* Avoid division by zero; use minimum range */
            range = 100;
        }

        /* normalized = (how much darker than white) / (full black-white range) * 1000 */
        int32_t norm = (diff_white * 1000) / range;

        /* Clamp to [0, 1000] */
        if (norm < 0)   norm = 0;
        if (norm > 1000) norm = 1000;

        ir->normalized[i] = (int16_t)norm;
    }
}

float ir_sensor_calc_position(IR_Sensor_t *ir) {
    float sum_weighted = 0.0f;
    float sum_val = 0.0f;

    /* Sensor weights: -2, -1, 0, +1, +2 for left-to-right positions */
    const float weights[IR_NUM] = {-2.0f, -1.0f, 0.0f, 1.0f, 2.0f};

    ir->line_detected = false;

    for (int i = 0; i < IR_NUM; i++) {
        /* Only sensors seeing the black line participate */
        if (ir->normalized[i] > IR_THRESHOLD) {
            sum_weighted += weights[i] * (float)ir->normalized[i];
            sum_val += (float)ir->normalized[i];
            ir->line_detected = true;
        }
    }

    if (sum_val < 10.0f) {
        /* Line not detected */
        ir->position = 0.0f;
    } else {
        /*
         * Position = (weighted_sum / sum) * scale_factor
         * Scale of 500 maps [-2, +2] weight range to [-1000, +1000]
         */
        ir->position = (sum_weighted / sum_val) * IR_POSITION_SCALE;
    }

    return ir->position;
}

void ir_calibrate_white(IR_Sensor_t *ir) {
    /* Take multiple samples over white surface and average */
    uint32_t sum[IR_NUM] = {0};
    const int samples = 20;

    for (int s = 0; s < samples; s++) {
        ir_sensor_read_raw(ir);
        for (int i = 0; i < IR_NUM; i++) {
            sum[i] += ir->raw[i];
        }
        /* Short delay between samples (replace with actual delay) */
        for (volatile int d = 0; d < 1000; d++);
    }

    for (int i = 0; i < IR_NUM; i++) {
        ir->white_ref[i] = (uint16_t)(sum[i] / samples);
    }
}

void ir_calibrate_black(IR_Sensor_t *ir) {
    /* Take multiple samples over black line and average */
    uint32_t sum[IR_NUM] = {0};
    const int samples = 20;

    for (int s = 0; s < samples; s++) {
        ir_sensor_read_raw(ir);
        for (int i = 0; i < IR_NUM; i++) {
            sum[i] += ir->raw[i];
        }
        for (volatile int d = 0; d < 1000; d++);
    }

    for (int i = 0; i < IR_NUM; i++) {
        ir->black_ref[i] = (uint16_t)(sum[i] / samples);
    }

    ir->calibrated = true;
}

bool ir_sensor_all_white(IR_Sensor_t *ir) {
    for (int i = 0; i < IR_NUM; i++) {
        if (ir->normalized[i] > IR_THRESHOLD) {
            return false;
        }
    }
    return true;
}

bool ir_sensor_all_black(IR_Sensor_t *ir) {
    for (int i = 0; i < IR_NUM; i++) {
        if (ir->normalized[i] <= IR_THRESHOLD) {
            return false;
        }
    }
    return true;
}
