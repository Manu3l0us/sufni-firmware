#ifndef STATE_VIEWS_H
#define STATE_VIEWS_H

#include <stdbool.h>
#include <stdint.h>

#include "ssd1306.h"

// Which sensors answer. The IMUs are counted because up to three can be fitted.
struct sensor_view_model {
    bool fork_available;
    bool shock_available;
    uint8_t imus_available;
    uint8_t imus_expected; // 0: built without IMUs
    bool gps_expected;     // false: built without GPS
    bool gps_ok;           // while idle: the module answered at startup, while recording: there is a position fix
};

struct idle_view_model {
    bool battery_power;
    uint8_t voltage_percentage;
    bool time_known;
    uint8_t hour;
    uint8_t minute;
    struct sensor_view_model sensors;
};

struct recording_view_model {
    uint32_t elapsed_seconds;
    uint16_t file_index;
    bool battery_power;
    uint8_t voltage_percentage;
    struct sensor_view_model sensors;
};

// One step of the calibration: what to do before pressing the left button.
struct calibration_step_view {
    uint8_t number;
    uint8_t total;
    const char *title;
    const char *line1;
    const char *line2; // NULL: show whether the travel sensors answer
    bool fork_available;
    bool shock_available;
};

// A problem during calibration. The left button always repeats the step.
struct calibration_problem_view {
    const char *title;
    const char *line1;
    const char *line2;
    const char *right; // what the right button does
};

void display_message(ssd1306_t *disp, const char *message);
void display_message_with_subtitle(ssd1306_t *disp, const char *message, const char *subtitle);
// Explains an error code such as "SD ERR". The hint at the bottom says what to do next.
void display_error(ssd1306_t *disp, const char *code, const char *hint);
void display_wifi_view(ssd1306_t *disp, const char *status);
void display_gps_wait_view(ssd1306_t *disp, bool fix_ready, uint8_t satellites, float epe);
void display_idle_view(ssd1306_t *disp, const struct idle_view_model *model);
void display_calibration_step(ssd1306_t *disp, const struct calibration_step_view *view);
void display_calibration_problem(ssd1306_t *disp, const struct calibration_problem_view *view);
void display_recording_view(ssd1306_t *disp, const struct recording_view_model *model);

#endif // STATE_VIEWS_H
