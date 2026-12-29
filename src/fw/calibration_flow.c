#include "calibration_flow.h"
#include "../util/log.h"
#include "calibration_storage.h"
#include "display.h"
#include "hardware_config.h"
#include "helpers.h"
#include "sensor_setup.h"

#include "hardware/gpio.h"
#include "pico/time.h"

#include <string.h>

#define CAL_MAX_RETRIES 3
// About 1% of a linear sensor's range, or 3.5 degrees of a rotary one
#define MIN_CALIBRATION_TRAVEL 40

static bool has_any_imu(struct calibration_ctx *ctx) {
    return (ctx->imu_frame && ctx->imu_frame->available) || (ctx->imu_fork && ctx->imu_fork->available) ||
           (ctx->imu_rear && ctx->imu_rear->available);
}

static bool has_any_available_travel(struct calibration_ctx *ctx) {
    return ctx->fork->check_availability(ctx->fork) || ctx->shock->check_availability(ctx->shock);
}

static bool has_any_recordable_sensor(struct calibration_ctx *ctx) {
    return has_any_available_travel(ctx) || has_any_imu(ctx);
}

// Idle display update
static void idle_update(struct calibration_ctx *ctx, const char *message) {
    bool battery = on_battery();
    uint8_t voltage_pct = ((read_voltage() - BATTERY_MIN_V) / BATTERY_RANGE) * 100;

    char battery_str[5] = " PWR";
    if (battery) {
        if (voltage_pct > 99) {
            snprintf(battery_str, sizeof(battery_str), "FULL");
        } else {
            snprintf(battery_str, sizeof(battery_str), "% 3d%%", voltage_pct);
        }
    }

    ssd1306_clear(ctx->disp);
    ssd1306_draw_string(ctx->disp, 96, 0, 1, battery_str);
    ssd1306_draw_string(ctx->disp, 0, 0, 2, message);
    if (ctx->fork->check_availability(ctx->fork)) {
        ssd1306_draw_string(ctx->disp, 0, 24, 1, "fork");
    }
    if (ctx->shock->check_availability(ctx->shock)) {
        ssd1306_draw_string(ctx->disp, 40, 24, 1, "shock");
    }
    ssd1306_show(ctx->disp);
}

static void wait_for_release(uint button) {
    sleep_ms(50); // debounce
    while (!gpio_get(button)) { tight_loop_contents(); }
    sleep_ms(50); // debounce release
}

// Simple button poll to advance calibration steps
static void wait_for_left_button(struct calibration_ctx *ctx, const char *message) {
    absolute_time_t update_time = get_absolute_time();

    while (true) {
        // Update display periodically
        if (absolute_time_diff_us(get_absolute_time(), update_time) < 0) {
            update_time = make_timeout_time_ms(500);
            idle_update(ctx, message);
        }

        if (!gpio_get(BUTTON_LEFT)) {
            wait_for_release(BUTTON_LEFT);
            return;
        }

        sleep_ms(10);
    }
}

// ----------------------------------------------------------------------------
// Calibration steps

struct travel_calibration {
    struct travel_sensor *sensor;
    const char *error_message;
    const char *still_message;
    uint16_t expanded_baseline;
    bool used;
    bool failed;
};

// Returns true to retry (left button), false to go on (right button).
static bool ask_retry(struct calibration_ctx *ctx, const char *message, const char *choices) {
    LOG("CAL", "%s\n", message);
    display_message_with_subtitle(ctx->disp, message, choices);

    while (true) {
        if (!gpio_get(BUTTON_RIGHT)) {
            wait_for_release(BUTTON_RIGHT);
            return false;
        }
        if (!gpio_get(BUTTON_LEFT)) {
            wait_for_release(BUTTON_LEFT);
            return true;
        }
        sleep_ms(10);
    }
}

// Lets the user retry or go on without each sensor that failed. Returns false to retry.
static bool resolve_failures(struct calibration_ctx *ctx, struct travel_calibration travel[2]) {
    for (int i = 0; i < 2; i++) {
        if (travel[i].used && travel[i].failed) {
            if (ask_retry(ctx, travel[i].error_message, "L:retry R:skip")) {
                return false;
            }
            travel[i].used = false;
        }
    }
    return true;
}

static bool do_travel_expanded(struct calibration_ctx *ctx, struct travel_calibration travel[2]) {
    for (int i = 0; i < 2; i++) {
        struct travel_sensor *sensor = travel[i].sensor;
        if (travel[i].used) {
            sensor->calibrate_expanded(sensor);
            travel[i].expanded_baseline = sensor->baseline;
            travel[i].failed = sensor->baseline == TRAVEL_NOT_CALIBRATED;
        }
    }
    return resolve_failures(ctx, travel);
}

static bool do_travel_compressed(struct calibration_ctx *ctx, struct travel_calibration travel[2]) {
    bool still[2] = {false, false};

    for (int i = 0; i < 2; i++) {
        struct travel_sensor *sensor = travel[i].sensor;
        if (travel[i].used) {
            sensor->calibrate_compressed(sensor);
            // A sensor that lost power between the steps has also lost its zero position.
            travel[i].failed = sensor->baseline != travel[i].expanded_baseline;
            still[i] = !travel[i].failed && sensor->measure(sensor) < MIN_CALIBRATION_TRAVEL;
        }
    }
    if (!resolve_failures(ctx, travel)) {
        return false;
    }
    for (int i = 0; i < 2; i++) {
        if (still[i] && ask_retry(ctx, travel[i].still_message, "L:retry R:use anyway")) {
            return false;
        }
    }
    return true;
}

static bool do_travel(struct calibration_ctx *ctx, struct travel_cal_data *result) {
    struct travel_calibration travel[2] = {
        {.sensor = ctx->fork, .error_message = "FORK ERR", .still_message = "FORK STILL", .used = true},
        {.sensor = ctx->shock, .error_message = "SHOCK ERR", .still_message = "SHOCK STIL", .used = true},
    };

    // A retry always starts with the expanded position again.
    while (true) {
        idle_update(ctx, "CAL EXP");
        wait_for_left_button(ctx, "CAL EXP");
        if (!do_travel_expanded(ctx, travel)) {
            continue;
        }
        if (!travel[0].used && !travel[1].used) {
            break;
        }

        idle_update(ctx, "CAL COMP");
        wait_for_left_button(ctx, "CAL COMP");
        if (do_travel_compressed(ctx, travel)) {
            break;
        }
    }

    if (travel[0].used) {
        result->fork_baseline = ctx->fork->baseline;
        result->fork_inverted = ctx->fork->inverted ? 1 : 0;
    }
    if (travel[1].used) {
        result->shock_baseline = ctx->shock->baseline;
        result->shock_inverted = ctx->shock->inverted ? 1 : 0;
    }
    return travel[0].used || travel[1].used;
}

static void do_imu_stationary(struct calibration_ctx *ctx) {
    display_message(ctx->disp, "IMU STAT..");
    LOG("CAL", "Starting IMU stationary calibration\n");

    if (ctx->imu_frame && ctx->imu_frame->available) {
        LOG("CAL", "Calibrating Frame IMU stationary\n");
        imu_sensor_calibrate_stationary(ctx->imu_frame);
    }
    if (ctx->imu_fork && ctx->imu_fork->available) {
        LOG("CAL", "Calibrating Fork IMU stationary\n");
        imu_sensor_calibrate_stationary(ctx->imu_fork);
    }
    if (ctx->imu_rear && ctx->imu_rear->available) {
        LOG("CAL", "Calibrating Rear IMU stationary\n");
        imu_sensor_calibrate_stationary(ctx->imu_rear);
    }

    LOG("CAL", "IMU stationary calibration complete\n");
}

static void copy_imu_cal_to_data(struct imu_sensor *imu, struct imu_cal_data *data) {
    data->present = true;
    memcpy(data->gyro_bias, imu->calibration.gyro_bias, sizeof(data->gyro_bias));
    memcpy(data->accel_bias, imu->calibration.accel_bias, sizeof(data->accel_bias));
    memcpy(data->rotation, &imu->calibration.rotation, sizeof(data->rotation));
    data->cal_temperature = imu->calibration.cal_temperature;
}

static void copy_data_to_imu_cal(struct imu_cal_data *data, struct imu_sensor *imu) {
    memcpy(imu->calibration.gyro_bias, data->gyro_bias, sizeof(data->gyro_bias));
    memcpy(imu->calibration.accel_bias, data->accel_bias, sizeof(data->accel_bias));
    memcpy(&imu->calibration.rotation, data->rotation, sizeof(data->rotation));
    imu->calibration.cal_temperature = data->cal_temperature;
}

static void start_travel_sensor(struct travel_sensor *sensor, uint16_t baseline, bool inverted) {
    if (baseline == TRAVEL_NOT_CALIBRATED) {
        // Without a zero position the readings mean nothing, so record the sensor as absent.
        sensor->available = false;
        return;
    }
    sensor->check_availability(sensor);
    sensor->start(sensor, baseline, inverted);
}

static void apply_loaded_calibration(struct calibration_ctx *ctx, const struct calibration_data *data) {
    start_travel_sensor(ctx->fork, data->travel.fork_baseline, data->travel.fork_inverted != 0);
    start_travel_sensor(ctx->shock, data->travel.shock_baseline, data->travel.shock_inverted != 0);

    LOG("CAL", "Fork sensor: baseline=0x%04x, inverted=%d, available=%d\n", data->travel.fork_baseline,
        data->travel.fork_inverted, ctx->fork->available);
    LOG("CAL", "Shock sensor: baseline=0x%04x, inverted=%d, available=%d\n", data->travel.shock_baseline,
        data->travel.shock_inverted, ctx->shock->available);

#if HAS_IMU
    if (ctx->imu_frame && imu_sensor_available(ctx->imu_frame) && data->imu_frame.present) {
        copy_data_to_imu_cal((struct imu_cal_data *)&data->imu_frame, ctx->imu_frame);
        LOG("CAL", "Frame IMU calibration applied\n");
    }

    if (ctx->imu_fork && imu_sensor_available(ctx->imu_fork) && data->imu_fork.present) {
        copy_data_to_imu_cal((struct imu_cal_data *)&data->imu_fork, ctx->imu_fork);
        LOG("CAL", "Fork IMU calibration applied\n");
    }

    if (ctx->imu_rear && imu_sensor_available(ctx->imu_rear) && data->imu_rear.present) {
        copy_data_to_imu_cal((struct imu_cal_data *)&data->imu_rear, ctx->imu_rear);
        LOG("CAL", "Rear IMU calibration applied\n");
    }
#endif
}

static void do_imu_tilt(struct calibration_ctx *ctx, struct calibration_data *result) {
    display_message(ctx->disp, "IMU TILT..");
    LOG("CAL", "Starting IMU tilt calibration\n");

    if (ctx->imu_frame && ctx->imu_frame->available) {
        LOG("CAL", "Calibrating Frame IMU tilt\n");
        imu_sensor_calibrate_tilted(ctx->imu_frame);
    }
    if (ctx->imu_fork && ctx->imu_fork->available) {
        LOG("CAL", "Calibrating Fork IMU tilt\n");
        imu_sensor_calibrate_tilted(ctx->imu_fork);
    }
    if (ctx->imu_rear && ctx->imu_rear->available) {
        LOG("CAL", "Calibrating Rear IMU tilt\n");
        imu_sensor_calibrate_tilted(ctx->imu_rear);
    }

    LOG("CAL", "IMU tilt calibration complete\n");

    if (ctx->imu_frame && ctx->imu_frame->available) {
        copy_imu_cal_to_data(ctx->imu_frame, &result->imu_frame);
    }
    if (ctx->imu_fork && ctx->imu_fork->available) {
        copy_imu_cal_to_data(ctx->imu_fork, &result->imu_fork);
    }
    if (ctx->imu_rear && ctx->imu_rear->available) {
        copy_imu_cal_to_data(ctx->imu_rear, &result->imu_rear);
    }
}

// ----------------------------------------------------------------------------
// Public API

bool calibration_check_needed(struct calibration_ctx *ctx) {
    struct calibration_data data;

    gpio_init(BUTTON_LEFT);
    gpio_pull_up(BUTTON_LEFT);
    gpio_init(BUTTON_RIGHT);
    gpio_pull_up(BUTTON_RIGHT);

    bool calibrated = calibration_load(&data);
    bool button_pressed = !gpio_get(BUTTON_LEFT);

    LOG("CAL", "Calibration %s, button %s\n", calibrated ? "found" : "missing or invalid",
        button_pressed ? "pressed" : "not pressed");

    return !calibrated || button_pressed;
}

bool calibration_run(struct calibration_ctx *ctx) {
    LOG("CAL", "Entering calibration mode\n");

    // Wait for the button used to enter calibration to be released
    while (!gpio_get(BUTTON_LEFT)) { tight_loop_contents(); }
    sleep_ms(100);

    for (int attempt = 0; attempt < CAL_MAX_RETRIES; attempt++) {
        // Nothing is saved until every step is done, so the previous calibration survives a failed attempt.
        struct calibration_data result = {
            .travel = {.fork_baseline = TRAVEL_NOT_CALIBRATED, .shock_baseline = TRAVEL_NOT_CALIBRATED},
        };

        if (!has_any_recordable_sensor(ctx)) {
            LOG("CAL", "No travel or IMU sensors available for calibration\n");
            display_message(ctx->disp, "NO SENS");
            sleep_ms(1000);
            continue;
        }

        bool travel_calibrated = has_any_available_travel(ctx) && do_travel(ctx, &result.travel);
        if (!travel_calibrated && !has_any_imu(ctx)) {
            display_message(ctx->disp, "CAL ERR");
            sleep_ms(1000);
            continue;
        }

        if (has_any_imu(ctx)) {
            idle_update(ctx, "IMU LEVEL");
            wait_for_left_button(ctx, "IMU LEVEL");
            do_imu_stationary(ctx);

            idle_update(ctx, "IMU TILT");
            wait_for_left_button(ctx, "IMU TILT");
            do_imu_tilt(ctx, &result);
        }

        if (!calibration_save(&result)) {
            display_message(ctx->disp, "SAVE ERR");
            sleep_ms(1000);
            continue;
        }

        display_message(ctx->disp, "CAL OK");
        sleep_ms(1000);
        return true;
    }

    LOG("CAL", "Calibration failed after %d attempts\n", CAL_MAX_RETRIES);
    display_message(ctx->disp, "CAL FAIL");
    return false;
}

bool calibration_apply_to_sensors(struct calibration_ctx *ctx) {
    // Wait for at least one recordable sensor. Travel can be absent for IMU-only bench tests.
    absolute_time_t timeout = make_timeout_time_ms(3000);
    while (!has_any_recordable_sensor(ctx)) {
        if (absolute_time_diff_us(get_absolute_time(), timeout) < 0) {
            return false;
        }
        sleep_ms(10);
    }

    struct calibration_data data;
    if (!calibration_load(&data)) {
        return false;
    }

    apply_loaded_calibration(ctx, &data);

    return ctx->fork->available || ctx->shock->available || has_any_imu(ctx);
}

bool calibration_refresh_active_sensors(void) {
    struct calibration_data data;
    struct calibration_ctx ctx = {
        .fork = &fork_sensor,
        .shock = &shock_sensor,
#if HAS_IMU
        .imu_frame = &imu_frame,
        .imu_fork = &imu_fork,
        .imu_rear = &imu_rear,
#endif
        .disp = NULL,
    };

    if (!calibration_load(&data)) {
        return false;
    }

    apply_loaded_calibration(&ctx, &data);
    return true;
}
