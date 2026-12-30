#include "ui_draw.h"

#include "hardware_config.h"

#include <string.h>

extern const uint8_t font_8x5[]; // defined in the display library

#define FONT_HEADER     5
#define FONT_COLUMNS    5
#define FONT_ROWS       8
#define FONT_FIRST      ' '
#define FONT_LAST       '~'
#define SMALL_ADVANCE   6
#define MAX_SCALE       4
#define MAX_GLYPH_ROWS  (FONT_ROWS * MAX_SCALE)
#define SPACE_COLUMNS   3
#define ROW_BIT(column) (1u << (column))

// 8 rows each, leftmost pixel = highest bit
static const uint8_t icons[][UI_ICON_SIZE] = {
    [UI_ICON_CHECK] = {0x00, 0x01, 0x03, 0x86, 0xcc, 0x78, 0x30, 0x00},
    [UI_ICON_CROSS] = {0x00, 0xc6, 0x6c, 0x38, 0x38, 0x6c, 0xc6, 0x00},
    [UI_ICON_CARD] = {0x3e, 0x6a, 0xea, 0xfe, 0xfe, 0xfe, 0xfe, 0xfe},
    [UI_ICON_WIFI] = {0x3c, 0x42, 0x99, 0x24, 0x42, 0x18, 0x18, 0x00},
    [UI_ICON_PLUG] = {0x24, 0x24, 0x7e, 0x7e, 0x3c, 0x18, 0x18, 0x18},
    [UI_ICON_GPS] = {0x3c, 0x66, 0x66, 0x7e, 0x3c, 0x3c, 0x18, 0x18},
};

struct glyph {
    uint32_t rows[MAX_GLYPH_ROWS]; // bit n = column n
    uint32_t width;
    uint32_t height;
};

static void load_glyph(struct glyph *glyph, char c) {
    memset(glyph, 0, sizeof(*glyph));
    glyph->height = FONT_ROWS;
    glyph->width = SPACE_COLUMNS;
    if (c <= FONT_FIRST || c > FONT_LAST) {
        return;
    }

    const uint8_t *columns = &font_8x5[FONT_HEADER + (c - FONT_FIRST) * FONT_COLUMNS];
    uint32_t first = 0;
    uint32_t last = FONT_COLUMNS - 1;
    if (c < '0' || c > '9') { // digits keep their full width, so that a running clock doesn't move
        while (first < last && columns[first] == 0) { first++; }
        while (last > first && columns[last] == 0) { last--; }
    }
    glyph->width = last - first + 1;
    for (uint32_t column = first; column <= last; column++) {
        for (uint32_t row = 0; row < FONT_ROWS; row++) {
            if (columns[column] & (1u << row)) {
                glyph->rows[row] |= ROW_BIT(column - first);
            }
        }
    }
}

// Doubles the size. Each quarter of a pixel takes the colour of two equal neighbours, which rounds corners ("Scale2x").
static void double_glyph(struct glyph *glyph) {
    struct glyph big = {.width = glyph->width * 2, .height = glyph->height * 2};

    for (uint32_t y = 0; y < glyph->height; y++) {
        uint32_t row = glyph->rows[y];
        uint32_t above = y > 0 ? glyph->rows[y - 1] : 0;
        uint32_t below = y + 1 < glyph->height ? glyph->rows[y + 1] : 0;
        for (uint32_t x = 0; x < glyph->width; x++) {
            bool center = row & ROW_BIT(x);
            bool up = above & ROW_BIT(x);
            bool down = below & ROW_BIT(x);
            bool left = x > 0 && (row & ROW_BIT(x - 1));
            bool right = row & ROW_BIT(x + 1);
            bool smooth = up != down && left != right;
            bool top_left = smooth && left == up ? left : center;
            bool top_right = smooth && right == up ? right : center;
            bool bottom_left = smooth && left == down ? left : center;
            bool bottom_right = smooth && right == down ? right : center;
            big.rows[2 * y] |= (top_left ? ROW_BIT(2 * x) : 0) | (top_right ? ROW_BIT(2 * x + 1) : 0);
            big.rows[2 * y + 1] |= (bottom_left ? ROW_BIT(2 * x) : 0) | (bottom_right ? ROW_BIT(2 * x + 1) : 0);
        }
    }

    // Where strokes meet, rounding leaves single empty pixels, for example in the "3".
    *glyph = big;
    for (uint32_t y = 1; y + 1 < big.height; y++) {
        glyph->rows[y] |= big.rows[y - 1] & big.rows[y + 1] & (big.rows[y] << 1) & (big.rows[y] >> 1);
    }
}

uint32_t ui_text_width(uint32_t scale, const char *text) {
    uint32_t width = 0;
    for (; *text != '\0'; text++) {
        struct glyph glyph;
        load_glyph(&glyph, *text);
        width += (glyph.width + 1) * scale;
    }
    return width > 0 ? width - scale : 0;
}

void ui_draw_text(ssd1306_t *disp, uint32_t x, uint32_t y, uint32_t scale, const char *text) {
    for (; *text != '\0'; text++) {
        struct glyph glyph;
        load_glyph(&glyph, *text);
        for (uint32_t s = scale; s > 1; s /= 2) { double_glyph(&glyph); }
        for (uint32_t row = 0; row < glyph.height; row++) {
            for (uint32_t column = 0; column < glyph.width; column++) {
                if (glyph.rows[row] & ROW_BIT(column)) {
                    ssd1306_draw_pixel(disp, x + column, y + row);
                }
            }
        }
        x += glyph.width + scale;
    }
}

static uint32_t centered(uint32_t width) { return width < DISPLAY_WIDTH ? (DISPLAY_WIDTH - width) / 2 : 0; }

static uint32_t small_width(const char *text) {
    uint32_t length = strlen(text);
    return length > 0 ? length * SMALL_ADVANCE - 1 : 0;
}

void ui_draw_text_centered(ssd1306_t *disp, uint32_t y, uint32_t scale, const char *text) {
    ui_draw_text(disp, centered(ui_text_width(scale, text)), y, scale, text);
}

void ui_draw_small_centered(ssd1306_t *disp, uint32_t y, const char *text) {
    ssd1306_draw_string(disp, centered(small_width(text)), y, 1, text);
}

void ui_draw_small_right(ssd1306_t *disp, uint32_t y, const char *text) {
    ssd1306_draw_string(disp, DISPLAY_WIDTH - small_width(text), y, 1, text);
}

void ui_draw_icon(ssd1306_t *disp, uint32_t x, uint32_t y, enum ui_icon icon) {
    for (uint32_t row = 0; row < UI_ICON_SIZE; row++) {
        for (uint32_t column = 0; column < UI_ICON_SIZE; column++) {
            if (icons[icon][row] & (0x80u >> column)) {
                ssd1306_draw_pixel(disp, x + column, y + row);
            }
        }
    }
}

// 16 x 8 pixels
void ui_draw_battery(ssd1306_t *disp, uint32_t x, uint32_t y, uint8_t percentage) {
    uint32_t level = percentage > 100 ? 100 : percentage;
    ssd1306_draw_square(disp, x, y, 14, 1);
    ssd1306_draw_square(disp, x, y + 7, 14, 1);
    ssd1306_draw_square(disp, x, y, 1, 8);
    ssd1306_draw_square(disp, x + 13, y, 1, 8);
    ssd1306_draw_square(disp, x + 14, y + 2, 2, 4);
    uint32_t bar = (level * 10 + 50) / 100;
    if (bar > 0) {
        ssd1306_draw_square(disp, x + 2, y + 2, bar, 4);
    }
}
