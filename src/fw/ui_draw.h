#ifndef UI_DRAW_H
#define UI_DRAW_H

#include "ssd1306.h"

#include <stdbool.h>
#include <stdint.h>

enum ui_icon {
    UI_ICON_CHECK,
    UI_ICON_CROSS,
    UI_ICON_CARD,
    UI_ICON_WIFI,
    UI_ICON_PLUG,
    UI_ICON_GPS,
};

#define UI_ICON_SIZE 8

// Large text: the 5x7 font enlarged 2 or 4 times with rounded corners and diagonals.
void ui_draw_text(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t scale, const char *text);
uint32_t ui_text_width(uint32_t scale, const char *text);
void ui_draw_text_centered(ssd1306_t *disp, uint32_t y, uint32_t scale, const char *text);

// Small text in the original 5x7 font
void ui_draw_small_centered(ssd1306_t *disp, uint32_t y, const char *text);
void ui_draw_small_right(ssd1306_t *disp, uint32_t y, const char *text);

void ui_draw_icon(ssd1306_t *disp, uint32_t x, uint32_t y, enum ui_icon icon);
void ui_draw_battery(ssd1306_t *disp, uint32_t x, uint32_t y, uint8_t percentage);

#endif // UI_DRAW_H
