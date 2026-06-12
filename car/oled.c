/**
 * @file    oled.c
 * @brief   OLED display implementation (SSD1306 via I2C)
 * @author  Self-Aiming Device Team
 * @date    2026-06-12
 */

#include "oled.h"
#include <string.h>
#include <stdio.h>

/* --- Display buffer --- */
static uint8_t oled_buffer[OLED_WIDTH * OLED_HEIGHT / 8];

/* --- SSD1306 I2C address --- */
#define SSD1306_I2C_ADDR    0x3C
#define SSD1306_CMD_MODE    0x00
#define SSD1306_DATA_MODE   0x40

/* --- 6x8 ASCII font (partial, 32-127) --- */
static const uint8_t font_6x8[][6] = {
    {0x00,0x00,0x00,0x00,0x00,0x00}, /* space */
    {0x00,0x00,0x5F,0x00,0x00,0x00}, /* ! */
    {0x00,0x07,0x00,0x07,0x00,0x00}, /* " */
    {0x14,0x7F,0x14,0x7F,0x14,0x00}, /* # */
    {0x24,0x2A,0x7F,0x2A,0x12,0x00}, /* $ */
    {0x23,0x13,0x08,0x64,0x62,0x00}, /* % */
    {0x36,0x49,0x55,0x22,0x50,0x00}, /* & */
    {0x00,0x05,0x03,0x00,0x00,0x00}, /* ' */
    {0x00,0x1C,0x22,0x41,0x00,0x00}, /* ( */
    {0x00,0x41,0x22,0x1C,0x00,0x00}, /* ) */
    {0x08,0x2A,0x1C,0x2A,0x08,0x00}, /* * */
    {0x08,0x08,0x3E,0x08,0x08,0x00}, /* + */
    {0x00,0x50,0x30,0x00,0x00,0x00}, /* , */
    {0x08,0x08,0x08,0x08,0x08,0x00}, /* - */
    {0x00,0x60,0x60,0x00,0x00,0x00}, /* . */
    {0x20,0x10,0x08,0x04,0x02,0x00}, /* / */
    {0x3E,0x51,0x49,0x45,0x3E,0x00}, /* 0 */
    {0x00,0x42,0x7F,0x40,0x00,0x00}, /* 1 */
    {0x42,0x61,0x51,0x49,0x46,0x00}, /* 2 */
    {0x21,0x41,0x45,0x4B,0x31,0x00}, /* 3 */
    {0x18,0x14,0x12,0x7F,0x10,0x00}, /* 4 */
    {0x27,0x45,0x45,0x45,0x39,0x00}, /* 5 */
    {0x3C,0x4A,0x49,0x49,0x30,0x00}, /* 6 */
    {0x01,0x71,0x09,0x05,0x03,0x00}, /* 7 */
    {0x36,0x49,0x49,0x49,0x36,0x00}, /* 8 */
    {0x06,0x49,0x49,0x29,0x1E,0x00}, /* 9 */
    {0x00,0x36,0x36,0x00,0x00,0x00}, /* : */
    {0x00,0x56,0x36,0x00,0x00,0x00}, /* ; */
    {0x00,0x08,0x14,0x22,0x41,0x00}, /* < */
    {0x14,0x14,0x14,0x14,0x14,0x00}, /* = */
    {0x41,0x22,0x14,0x08,0x00,0x00}, /* > */
    {0x02,0x01,0x51,0x09,0x06,0x00}, /* ? */
    {0x32,0x49,0x79,0x41,0x3E,0x00}, /* @ */
    {0x7E,0x11,0x11,0x11,0x7E,0x00}, /* A */
    {0x7F,0x49,0x49,0x49,0x36,0x00}, /* B */
    {0x3E,0x41,0x41,0x41,0x22,0x00}, /* C */
    {0x7F,0x41,0x41,0x22,0x1C,0x00}, /* D */
    {0x7F,0x49,0x49,0x49,0x41,0x00}, /* E */
    {0x7F,0x09,0x09,0x01,0x01,0x00}, /* F */
    {0x3E,0x41,0x41,0x51,0x32,0x00}, /* G */
    {0x7F,0x08,0x08,0x08,0x7F,0x00}, /* H */
    {0x00,0x41,0x7F,0x41,0x00,0x00}, /* I */
    {0x20,0x40,0x41,0x3F,0x01,0x00}, /* J */
    {0x7F,0x08,0x14,0x22,0x41,0x00}, /* K */
    {0x7F,0x40,0x40,0x40,0x40,0x00}, /* L */
    {0x7F,0x02,0x04,0x02,0x7F,0x00}, /* M */
    {0x7F,0x04,0x08,0x10,0x7F,0x00}, /* N */
    {0x3E,0x41,0x41,0x41,0x3E,0x00}, /* O */
    {0x7F,0x09,0x09,0x09,0x06,0x00}, /* P */
    {0x3E,0x41,0x51,0x21,0x5E,0x00}, /* Q */
    {0x7F,0x09,0x19,0x29,0x46,0x00}, /* R */
    {0x46,0x49,0x49,0x49,0x31,0x00}, /* S */
    {0x01,0x01,0x7F,0x01,0x01,0x00}, /* T */
    {0x3F,0x40,0x40,0x40,0x3F,0x00}, /* U */
    {0x1F,0x20,0x40,0x20,0x1F,0x00}, /* V */
    {0x7F,0x20,0x18,0x20,0x7F,0x00}, /* W */
    {0x63,0x14,0x08,0x14,0x63,0x00}, /* X */
    {0x03,0x04,0x78,0x04,0x03,0x00}, /* Y */
    {0x61,0x51,0x49,0x45,0x43,0x00}, /* Z */
};

/* --- I2C send (conceptual — replace with actual I2C driver) --- */
static void i2c_send_cmd(uint8_t cmd) {
    /*
     * Replace with DriverLib I2C calls:
     * DL_I2C_start(I2C0, SSD1306_I2C_ADDR << 1);
     * DL_I2C_write(I2C0, SSD1306_CMD_MODE);
     * DL_I2C_write(I2C0, cmd);
     * DL_I2C_stop(I2C0);
     */
    (void)cmd; /* Suppress unused warning */
}

static void i2c_send_data(uint8_t *data, int len) {
    /*
     * Replace with actual I2C block write:
     * DL_I2C_start(I2C0, SSD1306_I2C_ADDR << 1);
     * DL_I2C_write(I2C0, SSD1306_DATA_MODE);
     * for (int i = 0; i < len; i++) DL_I2C_write(I2C0, data[i]);
     * DL_I2C_stop(I2C0);
     */
    (void)data; (void)len;
}

void oled_init(void) {
    memset(oled_buffer, 0, sizeof(oled_buffer));

    /* SSD1306 initialization sequence */
    i2c_send_cmd(0xAE); /* Display off */
    i2c_send_cmd(0xD5); i2c_send_cmd(0x80); /* Set display clock */
    i2c_send_cmd(0xA8); i2c_send_cmd(0x3F); /* Set multiplex */
    i2c_send_cmd(0xD3); i2c_send_cmd(0x00); /* Set display offset */
    i2c_send_cmd(0x40); /* Set start line */
    i2c_send_cmd(0x8D); i2c_send_cmd(0x14); /* Charge pump */
    i2c_send_cmd(0x20); i2c_send_cmd(0x00); /* Memory mode: horizontal */
    i2c_send_cmd(0xA1); /* Segment remap */
    i2c_send_cmd(0xC8); /* COM scan direction */
    i2c_send_cmd(0xDA); i2c_send_cmd(0x12); /* COM pins */
    i2c_send_cmd(0x81); i2c_send_cmd(0xCF); /* Contrast */
    i2c_send_cmd(0xD9); i2c_send_cmd(0xF1); /* Pre-charge */
    i2c_send_cmd(0xDB); i2c_send_cmd(0x40); /* VCOM detect */
    i2c_send_cmd(0xA4); /* Display on resume */
    i2c_send_cmd(0xA6); /* Normal display */
    i2c_send_cmd(0xAF); /* Display on */

    oled_clear();
    oled_update();
}

void oled_clear(void) {
    memset(oled_buffer, 0, sizeof(oled_buffer));
}

void oled_update(void) {
    /*
     * Send entire buffer to OLED via I2C.
     * SSD1306 page addressing mode: 8 pages of 128 bytes.
     */
    for (int page = 0; page < 8; page++) {
        i2c_send_cmd(0xB0 + page);  /* Set page */
        i2c_send_cmd(0x00);          /* Set lower column */
        i2c_send_cmd(0x10);          /* Set higher column */
        i2c_send_data(&oled_buffer[page * OLED_WIDTH], OLED_WIDTH);
    }
}

static void draw_pixel(int x, int y, bool on) {
    if (x < 0 || x >= OLED_WIDTH || y < 0 || y >= OLED_HEIGHT) return;

    int byte_idx = x + (y / 8) * OLED_WIDTH;
    int bit_idx = y % 8;

    if (on) {
        oled_buffer[byte_idx] |= (1 << bit_idx);
    } else {
        oled_buffer[byte_idx] &= ~(1 << bit_idx);
    }
}

static void draw_char(int x, int y, char c) {
    if (c < 32 || c > 126) c = ' ';
    int idx = c - 32;

    for (int col = 0; col < 6; col++) {
        uint8_t bits = font_6x8[idx][col];
        for (int row = 0; row < 8; row++) {
            draw_pixel(x + col, y + row, (bits >> row) & 0x01);
        }
    }
}

void oled_draw_string(int x, int y, const char *str) {
    int cx = x;
    while (*str) {
        if (cx + 6 > OLED_WIDTH) break;
        draw_char(cx, y, *str);
        cx += 6;
        str++;
    }
}

void oled_draw_int(int x, int y, const char *label, int value) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%s%d", label, value);
    oled_draw_string(x, y, buf);
}

void oled_draw_float(int x, int y, const char *label, float value) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%s%.1f", label, value);
    oled_draw_string(x, y, buf);
}

void oled_draw_status(int current_lap, int target_laps,
                      float speed, float distance, bool running) {
    oled_clear();

    char line1[32];
    snprintf(line1, sizeof(line1), "Laps: %d / %d", current_lap, target_laps);
    oled_draw_string(0, 0, line1);

    char line2[32];
    snprintf(line2, sizeof(line2), "Spd: %.1f cm/s", speed);
    oled_draw_string(0, 16, line2);

    char line3[32];
    snprintf(line3, sizeof(line3), "Dist: %.1f cm", distance);
    oled_draw_string(0, 32, line3);

    oled_draw_string(0, 48, running ? "RUNNING..." : "STOPPED");

    oled_update();
}

void oled_draw_startup(void) {
    oled_clear();
    oled_draw_string(0, 0,  "Self-Aiming");
    oled_draw_string(0, 16, "Device v1.0");
    oled_draw_string(0, 32, "SET LAPS: +/-");
    oled_draw_string(0, 48, "START to run");
    oled_update();
}

void oled_draw_complete(int total_laps, float total_time) {
    oled_clear();
    oled_draw_string(0, 0,  "==== DONE! ====");
    oled_draw_int(0, 16, "Laps: ", total_laps);
    oled_draw_float(0, 32, "Time: ", total_time);
    oled_draw_string(0, 48, "s");
    oled_update();
}
