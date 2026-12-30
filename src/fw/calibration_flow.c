#include "calibration_flow.h"
#include "../util/log.h"
#include "calibration_storage.h"
#include "display.h"
#include "hardware_config.h"
#include "sensor_setup.h"
#include "state_views.h"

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

static void wait_for_release(uint button) {
    sleep_ms(50); // debounce
    while (!gpio_get(button)) { tight_loop_contents(); }
    sleep_ms(50); // debounce release
}

// Shows what to do and waits for the left button. The display is updated while waiting, so that a sensor plugged in
// late shows up.
static void wait_for_step(struct calibration_ctx *ctx, uint8_t number, uint8_t total, const char *title,
                          const char *line1, const char *line2) {
    struct calibration_step_view view = {
        .number = number, .total = total, .title = title, .line1 = line1, .line2 = line2};
    absolute_time_t update_time = get_absolute_time();
    bool drawn = false;

    LOG("CAL", "Step %u/%u: %s\n", view.number, view.total, view.title);
    while (true) {
        if (!drawn || absolute_time_diff_us(get_absolute_time(), update_time) < 0) {
            drawn = true;
            update_time = make_timeout_time_ms(500);
            if (view.line2 == NULL) {
                view.fork_available = ctx->fork->check_availability(ctx->fork);
                view.shock_available = ctx->shock->check_availability(ctx->shock);
            }
            display_calibration_step(ctx->disp, &view);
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
    struct calibration_problem_view missing;
    struct calibration_problem_view still;
    uint16_t expanded_baseline;
    bool used;
    bool failed;
};

// Returns true to retry (left button), false to go on (right button).
static bool ask_retry(struct calibration_ctx *ctx, const struct calibration_problem_view *problem) {
    LOG("CAL", "%s: %s %s\n", problem->title, problem->line1, problem->line2);
    display_calibration_problem(ctx->disp, problem);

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
            if (ask_retry(ctx, &travel[i].missing)) {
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
        if (still[i] && ask_retry(ctx, &travel[i].still)) {
            return false;
        }
    }
    return true;
}

static bool do_travel(struct calibration_ctx *ctx, uint8_t total_steps, struct travel_cal_data *result) {
    static const char *const no_answer = "answer. Check cable.";
    static const char *const no_movement = "almost no movement.";
    struct travel_calibration travel[2] = {
        {.sensor = ctx->fork,
         .missing = {"No fork", "The sensor doesn't", no_answer, "go on without"},
         .still = {"Not moved", "The fork sensor saw", no_movement, "use it anyway"},
         .used = true},
        {.sensor = ctx->shock,
         .missing = {"No shock", "The sensor doesn't", no_answer, "go on without"},
         .still = {"Not moved", "The shock sensor saw", no_movement, "use it anyway"},
         .used = true},
    };

    // A retry always starts with the expanded position again.
    while (true) {
        wait_for_step(ctx, 1, total_steps, "Extend", "Wheels off the ground", NULL);
        if (!do_travel_expanded(ctx, travel)) {
            continue;
        }
        if (!travel[0].used && !travel[1].used) {
            break;
        }

        wait_for_step(ctx, 2, total_steps, "Compress", "Push down and hold", NULL);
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

struct imu_step {
    struct imu_sensor *sensor;
    struct imu_cal_data *result;
    const char *missing;
    bool used;
};

// An IMU without calibration records in its own directions and without zero point.
static void skip_imu(struct imu_step *imu) {
    imu->sensor->calibration = (struct imu_calibration)IMU_CALIBRATION_DEFAULT;
    imu->used = false;
}

static bool any_imu_used(const struct imu_step imus[3]) { return imus[0].used || imus[1].used || imus[2].used; }

// Both steps ask what to do about an IMU that can't be read. Returns true to repeat the step.
static bool retry_imu(struct calibration_ctx *ctx, struct imu_step *imu) {
    const struct calibration_problem_view problem = {"No IMU", imu->missing, "answer. Check cable.", "go on without"};
    if (ask_retry(ctx, &problem)) {
        return true;
    }
    skip_imu(imu);
    return false;
}

static void do_imu_stationary(struct calibration_ctx *ctx, uint8_t total_steps, struct imu_step imus[3]) {
    bool retry = true;
    while (retry && any_imu_used(imus)) {
        wait_for_step(ctx, total_steps - 1, total_steps, "Level", "Bike upright, both", "wheels on the ground");
        display_message_with_subtitle(ctx->disp, "Measuring", "Hold the bike still");
        LOG("CAL", "Starting IMU stationary calibration\n");

        retry = false;
        for (int i = 0; i < 3 && !retry; i++) {
            if (imus[i].used && !imu_sensor_calibrate_stationary(imus[i].sensor)) {
                retry = retry_imu(ctx, &imus[i]);
            }
        }
    }
}

static void do_imu_tilt(struct calibration_ctx *ctx, uint8_t total_steps, struct imu_step imus[3]) {
    bool retry = true;
    while (retry && any_imu_used(imus)) {
        bool too_small[3] = {false};

        wait_for_step(ctx, total_steps, total_steps, "Tilt", "Lift the front wheel", "and hold it there");
        display_message_with_subtitle(ctx->disp, "Measuring", "Hold the bike still");
        LOG("CAL", "Starting IMU tilt calibration\n");

        retry = false;
        for (int i = 0; i < 3 && !retry; i++) {
            if (imus[i].used) {
                enum imu_tilt_result tilt = imu_sensor_calibrate_tilted(imus[i].sensor);
                too_small[i] = tilt == IMU_TILT_TOO_SMALL;
                if (tilt == IMU_TILT_READ_FAILED) {
                    retry = retry_imu(ctx, &imus[i]);
                }
            }
        }
        if (!retry && (too_small[0] || too_small[1] || too_small[2])) {
            retry = ask_retry(ctx, &(struct calibration_problem_view){"Too flat", "Lift the front wheel",
                                                                      "higher (10 degrees).", "go on without"});
            for (int i = 0; i < 3 && !retry; i++) {
                if (too_small[i]) {
                    skip_imu(&imus[i]);
                }
            }
        }
    }
}

// Returns false if no IMU was calibrated.
static bool do_imus(struct calibration_ctx *ctx, uint8_t total_steps, struct calibration_data *result) {
    struct imu_step imus[3] = {
        {.sensor = ctx->imu_frame, .result = &result->imu_frame, .missing = "The frame IMU doesn't"},
        {.sensor = ctx->imu_fork, .result = &result->imu_fork, .missing = "The fork IMU doesn't"},
        {.sensor = ctx->imu_rear, .result = &result->imu_rear, .missing = "The rear IMU doesn't"},
    };
    for (int i = 0; i < 3; i++) { imus[i].used = imus[i].sensor && imus[i].sensor->available; }

    do_imu_stationary(ctx, total_steps, imus);
    do_imu_tilt(ctx, total_steps, imus);

    for (int i = 0; i < 3; i++) {
        if (imus[i].used) {
            copy_imu_cal_to_data(imus[i].sensor, imus[i].result);
        }
    }
    return any_imu_used(imus);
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
            display_message_with_subtitle(ctx->disp, "No sensors", "Check the cables");
            sleep_ms(2000);
            continue;
        }

        bool has_travel = has_any_available_travel(ctx);
        uint8_t total_steps = (has_travel ? 2 : 0) + (has_any_imu(ctx) ? 2 : 0);
        bool travel_calibrated = has_travel && do_travel(ctx, total_steps, &result.travel);
        if (!travel_calibrated && !has_any_imu(ctx)) {
            display_message_with_subtitle(ctx->disp, "Not saved", "No sensor calibrated");
            sleep_ms(2000);
            continue;
        }

        bool imu_calibrated = has_any_imu(ctx) && do_imus(ctx, total_steps, &result);
        if (!travel_calibrated && !imu_calibrated) {
            display_message_with_subtitle(ctx->disp, "Not saved", "No sensor calibrated");
            sleep_ms(2000);
            continue;
        }

        if (!calibration_save(&result)) {
            display_message_with_subtitle(ctx->disp, "Not saved", "Card full or loose?");
            sleep_ms(2000);
            continue;
        }

        display_message_with_subtitle(ctx->disp, "Calibrated", "Saved to the SD card");
        sleep_ms(1000);
        return true;
    }

    LOG("CAL", "Calibration failed after %d attempts\n", CAL_MAX_RETRIES);
    display_message_with_subtitle(ctx->disp, "Failed", "restart to try again");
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
