/**
 * @file    oled.h
 * @brief   OLED display interface (SSD1306, 0.96", I2C)
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 *
 * Displays: target lap count, current lap, speed, status.
 */

#ifndef CAR_OLED_H
#define CAR_OLED_H

#include <stdint.h>
#include <stdbool.h>

/* --- Display dimensions --- */
#define OLED_WIDTH  128
#define OLED_HEIGHT 64

/*
 * Initialize OLED display over I2C (PB8=SCL, PB9=SDA).
 */
void oled_init(void);

/*
 * Clear display buffer.
 */
void oled_clear(void);

/*
 * Flush display buffer to OLED.
 */
void oled_update(void);

/*
 * Draw a string at (x, y) position.
 * Uses 6x8 pixel font.
 */
void oled_draw_string(int x, int y, const char *str);

/*
 * Draw an integer value (format: "Label: %d").
 */
void oled_draw_int(int x, int y, const char *label, int value);

/*
 * Draw a float value with 1 decimal place.
 */
void oled_draw_float(int x, int y, const char *label, float value);

/*
 * Draw the main status screen:
 *   Line 1: "Laps: X / Y"
 *   Line 2: "Speed: XX.X cm/s"
 *   Line 3: "Dist: XXX.X cm"
 *   Line 4: "Status: RUNNING/STOP"
 */
void oled_draw_status(int current_lap, int target_laps,
                      float speed, float distance, bool running);

/*
 * Draw startup screen.
 */
void oled_draw_startup(void);

/*
 * Draw completion screen.
 */
void oled_draw_complete(int total_laps, float total_time);

#endif /* CAR_OLED_H */
