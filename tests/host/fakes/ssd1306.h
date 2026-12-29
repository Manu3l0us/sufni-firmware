#pragma once
#include <stdint.h>

typedef struct {
    int unused;
} ssd1306_t;
void ssd1306_clear(ssd1306_t *disp);
void ssd1306_draw_string(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t scale, const char *text);
void ssd1306_show(ssd1306_t *disp);
