// Draws the firmware's screens into image files and checks that everything fits on the display.
#include "../../src/fw/state_views.h"
#include "../../src/fw/ui_draw.h"

#include "font.h"

#include <stdio.h>
#include <string.h>

static ssd1306_t disp;
static const char *out_dir;
static int failures;

void ssd1306_clear(ssd1306_t *d) { memset(d, 0, sizeof(*d)); }
void ssd1306_show(ssd1306_t *d) { (void)d; }

void ssd1306_draw_pixel(ssd1306_t *d, uint32_t x, uint32_t y) {
    if (x < 128 && y < 64) {
        d->pixels[y][x] = 1;
    } else {
        d->outside++;
    }
}

void ssd1306_draw_square(ssd1306_t *d, uint32_t x, uint32_t y, uint32_t width, uint32_t height) {
    for (uint32_t i = 0; i < width; i++) {
        for (uint32_t j = 0; j < height; j++) { ssd1306_draw_pixel(d, x + i, y + j); }
    }
}

void ssd1306_draw_string(ssd1306_t *d, uint32_t x, uint32_t y, uint32_t scale, const char *text) {
    for (; *text != '\0'; text++, x += 6 * scale) {
        for (uint32_t column = 0; column < 5; column++) {
            for (uint32_t row = 0; row < 8; row++) {
                if (font_8x5[5 + (*text - ' ') * 5 + column] & (1u << row)) {
                    ssd1306_draw_square(d, x + column * scale, y + row * scale, scale, scale);
                }
            }
        }
    }
}

static void save(const char *name) {
    char path[256];
    snprintf(path, sizeof(path), "%s/%s.pbm", out_dir, name);
    FILE *f = fopen(path, "w");
    if (f == NULL) {
        printf("FAIL       can't write %s\n", path);
        failures++;
        return;
    }
    fprintf(f, "P1\n128 64\n");
    for (int y = 0; y < 64; y++) {
        for (int x = 0; x < 128; x++) { fputc(disp.pixels[y][x] ? '1' : '0', f); }
        fputc('\n', f);
    }
    fclose(f);
    if (disp.outside > 0) {
        printf("FAIL       %s doesn't fit on the display\n", name);
        failures++;
    } else {
        printf("ok         %s\n", name);
    }
}

// Smoothing must not leave specks: empty pixels with four filled neighbours.
static void check_large_characters(void) {
    int specks = 0;
    for (uint32_t scale = 2; scale <= 4; scale *= 2) {
        for (char c = '!'; c <= '~'; c++) {
            ssd1306_clear(&disp);
            ui_draw_text(&disp, 1, 1, scale, (char[]){c, '\0'});
            for (int y = 1; y < 63; y++) {
                for (int x = 1; x < 127; x++) {
                    specks += !disp.pixels[y][x] && disp.pixels[y - 1][x] && disp.pixels[y + 1][x] &&
                              disp.pixels[y][x - 1] && disp.pixels[y][x + 1];
                }
            }
        }
    }
    printf("%s large characters without specks\n", specks ? "FAIL      " : "ok        ");
    failures += specks > 0;
}

int main(int argc, char **argv) {
    (void)argc;
    out_dir = argv[1];

    const struct sensor_view_model all = {true, true, 2, 2, false, false};
    const struct sensor_view_model some = {false, true, 1, 2, false, false};
    const struct sensor_view_model no_imu = {true, false, 0, 0, false, false};
    const struct sensor_view_model gps_ok = {true, true, 2, 2, true, true};
    const struct sensor_view_model gps_missing = {true, true, 1, 2, true, false};

    display_idle_view(&disp, &(struct idle_view_model){false, 0, true, 14, 37, all});
    save("idle-usb");
    display_idle_view(&disp, &(struct idle_view_model){true, 76, false, 0, 0, some});
    save("idle-battery");
    display_idle_view(&disp, &(struct idle_view_model){true, 100, true, 20, 48, no_imu});
    save("idle-full");
    display_idle_view(&disp, &(struct idle_view_model){true, 76, true, 14, 37, gps_ok});
    save("idle-gps");
    display_idle_view(&disp, &(struct idle_view_model){true, 100, true, 14, 37, gps_missing});
    save("idle-gps-missing");
    display_idle_view(&disp, &(struct idle_view_model){false, 0, true, 14, 37, gps_ok});
    save("idle-gps-usb");
    display_recording_view(&disp, &(struct recording_view_model){754, 42, false, 0, all});
    save("recording");
    display_recording_view(&disp, &(struct recording_view_model){9 * 3600 + 58 * 60 + 9, 65535, true, 100, some});
    save("recording-long");
    display_recording_view(&disp, &(struct recording_view_model){754, 42, true, 76, gps_ok});
    save("recording-gps");
    display_recording_view(&disp, &(struct recording_view_model){754, 65535, true, 8, gps_missing});
    save("recording-gps-lost");
    display_gps_wait_view(&disp, false, 5, 12.3f);
    save("gps-searching");
    display_gps_wait_view(&disp, true, 9, 2.1f);
    save("gps-ready");
    display_wifi_view(&disp, "connected");
    save("wifi");
    display_wifi_view(&disp, "app connected");
    save("wifi-app");

    static const char *const errors[][2] = {{"SD ERR", "error-card"},  {"BUF ERR", "error-card-slow"},
                                            {"FILE ERR", "error-file"}, {"CARD ERR", "error-no-card"},
                                            {"CONF ERR", "error-config"}, {"AON ERR", "error-clock"},
                                            {"TMR ERR", "error-other"}};
    for (size_t i = 0; i < sizeof(errors) / sizeof(errors[0]); i++) {
        display_error(&disp, errors[i][0], "restart to try again"); // the longest hint
        save(errors[i][1]);
    }

    display_error(&disp, "SD ERR", "press a button"); // while recording
    save("error-recording");

    static const struct {
        const char *name;
        struct calibration_step_view view;
    } steps[] = {
        {"cal-extend", {1, 4, "Extend", "Wheels off the ground", NULL, true, true}},
        {"cal-compress", {2, 4, "Compress", "Push down and hold", NULL, true, true}},
        {"cal-lost-shock", {2, 4, "Compress", "Push down and hold", NULL, true, false}},
        {"cal-level", {3, 4, "Level", "Bike upright, both", "wheels on the ground", false, false}},
        {"cal-tilt", {4, 4, "Tilt", "Lift the front wheel", "and hold it there", false, false}},
    };
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        display_calibration_step(&disp, &steps[i].view);
        save(steps[i].name);
    }

    static const struct {
        const char *name;
        struct calibration_problem_view view;
    } problems[] = {
        {"cal-no-fork", {"No fork", "The sensor doesn't", "answer. Check cable.", "go on without"}},
        {"cal-no-shock", {"No shock", "The sensor doesn't", "answer. Check cable.", "go on without"}},
        {"cal-not-moved", {"Not moved", "The shock sensor saw", "almost no movement.", "use it anyway"}},
        {"cal-no-imu", {"No IMU", "The frame IMU doesn't", "answer. Check cable.", "go on without"}},
        {"cal-too-flat", {"Too flat", "Lift the front wheel", "higher (10 degrees).", "go on without"}},
    };
    for (size_t i = 0; i < sizeof(problems) / sizeof(problems[0]); i++) {
        display_calibration_problem(&disp, &problems[i].view);
        save(problems[i].name);
    }

    static const char *const subtitles[][3] = {
        {"Set clock", "It stopped. Battery?", "clock-stopped"},
        {"No Wi-Fi", "Wi-Fi chip broken?", "wifi-chip"},
        {"Measuring", "Hold the bike still", "cal-measuring"}, {"Calibrated", "Saved to the SD card", "cal-saved"},
        {"Not saved", "Card full or loose?", "cal-not-saved"},  {"Failed", "restart to try again", "cal-failed"},
        {"Not saved", "No sensor calibrated", "cal-nothing"},   {"No sensors", "Check the cables", "cal-no-sensors"},
        {"Fork error", "65535 bad samples", "fork-errors"},     {"Shock error", "65535 bad samples", "shock-errors"},
        {"Frame IMU", "65535 bad samples", "frame-imu-errors"},
    };
    for (size_t i = 0; i < sizeof(subtitles) / sizeof(subtitles[0]); i++) {
        display_message_with_subtitle(&disp, subtitles[i][0], subtitles[i][1]);
        save(subtitles[i][2]);
    }

    static const char *const messages[][2] = {
        {"Starting", "starting"},     {"Sensors...", "sensors"},   {"No sensors", "no-sensors"},
        {"Saving...", "saving"},      {"Connecting", "connecting"}, {"No Wi-Fi", "no-wifi"},
        {"Wi-Fi error", "wifi-error"}, {"Wi-Fi busy", "wifi-busy"}, {"USB drive", "usb-drive"},
        {"Sleep...", "sleep"},
    };
    for (size_t i = 0; i < sizeof(messages) / sizeof(messages[0]); i++) {
        display_message(&disp, messages[i][0]);
        save(messages[i][1]);
    }
    check_large_characters();
    return failures > 0;
}
