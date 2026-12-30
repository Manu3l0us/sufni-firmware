#pragma once
// Draws into memory instead of the display, with the display library's own font.
#include <stdint.h>

typedef struct {
    uint8_t pixels[64][128];
    int outside; // pixels that didn't fit on the display
} ssd1306_t;

void ssd1306_clear(ssd1306_t *disp);
void ssd1306_draw_pixel(ssd1306_t *disp, uint32_t x, uint32_t y);
void ssd1306_draw_square(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t width, uint32_t height);
void ssd1306_draw_string(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t scale, const char *text);
void ssd1306_show(ssd1306_t *disp);
