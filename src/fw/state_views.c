#include "state_views.h"

#include "hardware_config.h"
#include "ui_draw.h"

#include <stdio.h>
#include <string.h>

#define TITLE_SCALE  2
#define DIGIT_SCALE  4
#define DIGITS_Y     16
#define BOTTOM_ROW_Y 56

static const struct {
    const char *code;
    const char *title;
    const char *line1;
    const char *line2;
} errors[] = {
    {"SD ERR", "Card error", "Writing failed. Card", "loose or full?"},
    {"BUF ERR", "Card slow", "The memory filled up.", "Try another card."},
    {"FILE ERR", "File error", "Couldn't create the", "recording. Card full?"},
    {"CARD ERR", "No card", "The SD card doesn't", "answer. Is it in?"},
    {"CONF ERR", "Bad CONFIG", "Check the CONFIG file", "on the SD card."},
    {"AON ERR", "Clock error", "The internal clock", "didn't start."},
};

void display_message(ssd1306_t *disp, const char *message) {
    ssd1306_clear(disp);
    ui_draw_text_centered(disp, 24, TITLE_SCALE, message);
    ssd1306_show(disp);
}

void display_message_with_subtitle(ssd1306_t *disp, const char *message, const char *subtitle) {
    ssd1306_clear(disp);
    ui_draw_text_centered(disp, 14, TITLE_SCALE, message);
    ui_draw_small_centered(disp, 40, subtitle);
    ssd1306_show(disp);
}

void display_error(ssd1306_t *disp, const char *code, const char *hint) {
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
        if (strcmp(errors[i].code, code) == 0) {
            ssd1306_clear(disp);
            ui_draw_text_centered(disp, 0, TITLE_SCALE, errors[i].title);
            ui_draw_small_centered(disp, 22, errors[i].line1);
            ui_draw_small_centered(disp, 33, errors[i].line2);
            ui_draw_small_centered(disp, BOTTOM_ROW_Y, hint);
            ssd1306_show(disp);
            return;
        }
    }
    display_message_with_subtitle(disp, code, hint);
}

void display_wifi_view(ssd1306_t *disp, const char *status) {
    ssd1306_clear(disp);
    uint32_t width = 2 * UI_ICON_SIZE + ui_text_width(TITLE_SCALE, "Wi-Fi");
    uint32_t x = (DISPLAY_WIDTH - width) / 2;
    ui_draw_icon(disp, x, 18, UI_ICON_WIFI);
    ui_draw_text(disp, x + 2 * UI_ICON_SIZE, 14, TITLE_SCALE, "Wi-Fi");
    ui_draw_small_centered(disp, 40, status);
    ssd1306_show(disp);
}

void display_gps_wait_view(ssd1306_t *disp, bool fix_ready, uint8_t satellites, float epe) {
    ssd1306_clear(disp);

    if (fix_ready) {
        ui_draw_text_centered(disp, 14, TITLE_SCALE, "GPS ready");
        ui_draw_small_centered(disp, BOTTOM_ROW_Y, "Left: start");
    } else {
        char status[24];

        ui_draw_text_centered(disp, 4, TITLE_SCALE, "GPS...");
        snprintf(status, sizeof(status), "%d satellites", satellites);
        ui_draw_small_centered(disp, 26, status);
        if (epe > 0.0f && epe < 1000.0f) {
            snprintf(status, sizeof(status), "accuracy %.1f m", epe);
            ui_draw_small_centered(disp, 37, status);
        }
        ui_draw_small_centered(disp, BOTTOM_ROW_Y, "Left: skip GPS");
    }

    ssd1306_show(disp);
}

static uint32_t draw_sensor(ssd1306_t *disp, uint32_t x, uint32_t y, bool available, const char *name) {
    ui_draw_icon(disp, x, y, available ? UI_ICON_CHECK : UI_ICON_CROSS);
    ssd1306_draw_string(disp, x + UI_ICON_SIZE + 1, y, 1, name);
    return x + UI_ICON_SIZE + 1 + strlen(name) * 6;
}

static void draw_sensors(ssd1306_t *disp, const struct sensor_view_model *sensors) {
    uint32_t x = draw_sensor(disp, 0, BOTTOM_ROW_Y, sensors->fork_available, "Fork");
    x = draw_sensor(disp, x + 3, BOTTOM_ROW_Y, sensors->shock_available, "Shock");
    if (sensors->imus_expected > 0) {
        char name[16] = "IMU";
        if (sensors->imus_available > 0 && sensors->imus_available < sensors->imus_expected) {
            snprintf(name, sizeof(name), "IMU%u/%u", sensors->imus_available, sensors->imus_expected);
        }
        draw_sensor(disp, x + 3, BOTTOM_ROW_Y, sensors->imus_available >= sensors->imus_expected, name);
    }
}

// A pin with a check mark or cross. Nothing without GPS support.
static void draw_gps(ssd1306_t *disp, uint32_t x, const struct sensor_view_model *sensors) {
    if (sensors->gps_expected) {
        ui_draw_icon(disp, x, 0, UI_ICON_GPS);
        ui_draw_icon(disp, x + UI_ICON_SIZE + 1, 0, sensors->gps_ok ? UI_ICON_CHECK : UI_ICON_CROSS);
    }
}

void display_idle_view(ssd1306_t *disp, const struct idle_view_model *model) {
    char text[8] = "--:--";

    ssd1306_clear(disp);
    ssd1306_draw_string(disp, 0, 0, 1, "Ready");

    if (model->battery_power) {
        char percentage[8];
        uint8_t level = model->voltage_percentage > 100 ? 100 : model->voltage_percentage;
        snprintf(percentage, sizeof(percentage), "%u%%", level);
        ui_draw_battery(disp, DISPLAY_WIDTH - 16, 0, level);
        ssd1306_draw_string(disp, DISPLAY_WIDTH - 20 - strlen(percentage) * 6, 0, 1, percentage);
    } else {
        ui_draw_small_right(disp, 0, "USB");
        ui_draw_icon(disp, DISPLAY_WIDTH - 28, 0, UI_ICON_PLUG);
    }

    draw_gps(disp, 45, &model->sensors);

    if (model->time_known) {
        snprintf(text, sizeof(text), "%02u:%02u", model->hour, model->minute);
    }
    ui_draw_text_centered(disp, DIGITS_Y, DIGIT_SCALE, text);
    draw_sensors(disp, &model->sensors);
    ssd1306_show(disp);
}

void display_calibration_step(ssd1306_t *disp, const struct calibration_step_view *view) {
    char step[8];

    ssd1306_clear(disp);
    ssd1306_draw_string(disp, 0, 0, 1, "Calibration");
    snprintf(step, sizeof(step), "%u/%u", view->number, view->total);
    ui_draw_small_right(disp, 0, step);
    ui_draw_text_centered(disp, 13, TITLE_SCALE, view->title);
    ui_draw_small_centered(disp, 33, view->line1);
    if (view->line2 != NULL) {
        ui_draw_small_centered(disp, 43, view->line2);
    } else {
        uint32_t x = draw_sensor(disp, 26, 43, view->fork_available, "Fork");
        draw_sensor(disp, x + 3, 43, view->shock_available, "Shock");
    }
    ui_draw_small_centered(disp, BOTTOM_ROW_Y, "Left: done");
    ssd1306_show(disp);
}

void display_calibration_problem(ssd1306_t *disp, const struct calibration_problem_view *view) {
    ssd1306_clear(disp);
    ui_draw_text_centered(disp, 0, TITLE_SCALE, view->title);
    ui_draw_small_centered(disp, 20, view->line1);
    ui_draw_small_centered(disp, 30, view->line2);
    ssd1306_draw_string(disp, 0, 46, 1, "Left:  try again");
    ssd1306_draw_string(disp, 0, BOTTOM_ROW_Y, 1, "Right:");
    ssd1306_draw_string(disp, 42, BOTTOM_ROW_Y, 1, view->right);
    ssd1306_show(disp);
}

void display_recording_view(ssd1306_t *disp, const struct recording_view_model *model) {
    char text[16];
    uint32_t hours = model->elapsed_seconds / 3600;
    uint32_t minutes = model->elapsed_seconds / 60 % 60;
    uint32_t seconds = model->elapsed_seconds % 60;

    ssd1306_clear(disp);

    if (seconds % 2 == 0) { // blinks to show that the recording is alive
        ssd1306_draw_square(disp, 1, 0, 5, 7);
        ssd1306_draw_square(disp, 0, 1, 7, 5);
    }
    ssd1306_draw_string(disp, 11, 0, 1, "REC");
    draw_gps(disp, 36, &model->sensors);
    if (model->battery_power) {
        ui_draw_battery(disp, 63, 0, model->voltage_percentage);
    } else {
        ui_draw_icon(disp, 67, 0, UI_ICON_PLUG);
    }
    snprintf(text, sizeof(text), "%05u", model->file_index);
    ui_draw_small_right(disp, 0, text);
    ui_draw_icon(disp, DISPLAY_WIDTH - 40, 0, UI_ICON_CARD);

    if (hours == 0) {
        snprintf(text, sizeof(text), "%02lu:%02lu", (unsigned long)minutes, (unsigned long)seconds);
        ui_draw_text_centered(disp, DIGITS_Y, DIGIT_SCALE, text);
    } else {
        char small[4];
        snprintf(text, sizeof(text), "%lu:%02lu", (unsigned long)hours, (unsigned long)minutes);
        snprintf(small, sizeof(small), "%02lu", (unsigned long)seconds);
        ui_draw_text(disp, 0, DIGITS_Y, DIGIT_SCALE, text); // not centered, so that it never moves
        ui_draw_text(disp, ui_text_width(DIGIT_SCALE, text) + 6, DIGITS_Y + 14, TITLE_SCALE, small);
    }

    draw_sensors(disp, &model->sensors);
    ssd1306_show(disp);
}
