// Runs the whole interactive calibration with an AS5600 fork, a linear shock sensor and a fork IMU.
#include "test.h"

#include "../../src/fw/calibration_flow.h"
#include "../../src/fw/calibration_storage.h"
#include "../../src/fw/hardware_config.h"
#include "../../src/fw/sensor_setup.h"

#include <string.h>

#define G 4096

struct imu_sensor imu_frame, imu_fork, imu_rear;

static ssd1306_t disp;
static struct calibration_ctx ctx = {.fork = &fork_sensor,
                                     .shock = &shock_sensor,
                                     .imu_frame = &imu_frame,
                                     .imu_fork = &imu_fork,
                                     .imu_rear = &imu_rear,
                                     .disp = &disp};
static int step;
static bool shock_reversed;
static bool imu_unplugged;
static int tilt_ax, tilt_az; // reading in the tilt step

static void read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    (void)imu;
    for (int i = 0; i < 6; i++) { raw[i] = 0; }
    if (!imu_unplugged) {
        raw[0] = step == 4 ? tilt_ax : 0;
        raw[2] = step == 4 ? tilt_az : G;
    }
}
static bool imu_present(struct imu_sensor *imu) { return imu->available; }

// The rider puts the bike in position, then presses: 1 expanded, 2 compressed, 3 level, 4 tilted.
static void rider(int press) {
    step = press;
    if (press == 1) {
        fake_as5600[0].angle = 1000;
        fake_adc[SHOCK_ADC] = shock_reversed ? 3500 : 500;
    } else if (press == 2) {
        fake_as5600[0].angle = 1900;
        fake_adc[SHOCK_ADC] = shock_reversed ? 1500 : 2500;
    }
}

static void setup(void) {
    step = 0;
    shock_reversed = false;
    imu_unplugged = false;
    tilt_ax = G / 2; // 30 degrees
    tilt_az = 3547;
    imu_fork = (struct imu_sensor){.available = true,
                                   .read_raw = read_raw,
                                   .check_availability = imu_present,
                                   .calibration = IMU_CALIBRATION_DEFAULT};
    fake_on_press = rider;
}

static void complete_calibration_is_saved_and_applied(void) {
    struct calibration_data data;
    setup();
    CHECK(calibration_run(&ctx));
    CHECK_INT(step, 4);
    CHECK(fake_display_showed("1/4 Extend"));
    CHECK(fake_display_showed("2/4 Compress"));
    CHECK(fake_display_showed("3/4 Level"));
    CHECK(fake_display_showed("4/4 Tilt"));
    CHECK(fake_display_showed("Calibrated"));
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 1000);
    CHECK_INT(data.travel.fork_inverted, 0);
    CHECK_INT(data.travel.shock_baseline, 500);
    CHECK(data.imu_fork.present);

    // After a restart the stored values are used.
    fork_sensor.baseline = shock_sensor.baseline = 0;
    CHECK(calibration_apply_to_sensors(&ctx));
    fake_as5600[0].angle = 1300;
    fake_adc[SHOCK_ADC] = 900;
    CHECK_INT(fork_sensor.measure(&fork_sensor), 300);
    CHECK_INT(shock_sensor.measure(&shock_sensor), 400);
}

static void reversed_shock_survives_restart(void) {
    setup();
    shock_reversed = true;
    CHECK(calibration_run(&ctx));
    shock_sensor.baseline = 0;
    shock_sensor.inverted = false;
    CHECK(calibration_apply_to_sensors(&ctx));
    fake_adc[SHOCK_ADC] = 3100;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 400);
}

static void unplug_fork(void) {
    fake_as5600[0].connected = false;
    memset(fake_as5600[0].regs, 0, sizeof(fake_as5600[0].regs)); // its zero position is lost with the power
}

static void check_only_shock_is_used(void) {
    struct calibration_data data;
    CHECK(fake_display_showed("No fork"));
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, TRAVEL_NOT_CALIBRATED);
    CHECK_INT(data.travel.shock_baseline, 500);

    // Plugged in later, the fork still has no zero position, so it must not be recorded.
    fake_as5600[0].connected = true;
    CHECK(calibration_apply_to_sensors(&ctx));
    CHECK(!fork_sensor.available);
    CHECK_INT(fork_sensor.measure(&fork_sensor), 0xffff);
    CHECK(shock_sensor.available);
}

static void rider_without_fork(int press) {
    rider(press);
    unplug_fork();
}
static void missing_fork_can_be_skipped(void) {
    setup();
    fake_on_press = rider_without_fork;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    check_only_shock_is_used();
}

static void rider_losing_fork_when_compressed(int press) {
    rider(press);
    if (press >= 2) {
        unplug_fork();
    }
}
static void fork_lost_between_steps_can_be_skipped(void) {
    setup();
    fake_on_press = rider_losing_fork_when_compressed;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    check_only_shock_is_used();
}

// Presses: 1 extended without fork, 2 retry with the fork plugged in, then the usual four.
static void rider_plugging_in_fork(int press) {
    if (press == 1) {
        rider(1);
        unplug_fork();
    } else if (press == 2) {
        fake_as5600[0].connected = true;
    } else {
        rider(press - 2);
    }
}
static void missing_fork_can_be_retried(void) {
    struct calibration_data data;
    setup();
    fake_on_press = rider_plugging_in_fork;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("No fork"));
    CHECK(fake_display_showed("Calibrated"));
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 1000);
}

// The cable drops out and comes back between the two steps. The encoder answers again, but forgot its zero position.
static void rider_with_loose_cable(int press) {
    if (press == 2) {
        unplug_fork();
        fake_as5600[0].connected = true;
    }
    // 3 is the retry, after which the four steps start again
    rider(press <= 3 ? press % 3 : press - 3);
}
static void fork_that_lost_power_is_noticed(void) {
    struct calibration_data data;
    setup();
    fake_on_press = rider_with_loose_cable;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("No fork"));
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 1000);
}

static void rider_not_moving_shock(int press) {
    rider(press);
    fake_adc[SHOCK_ADC] = 500;
}
static void shock_that_does_not_move_is_reported(void) {
    setup();
    fake_on_press = rider_not_moving_shock;
    fake_press_right = true; // use it anyway
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("The shock sensor saw"));
    CHECK(!fake_display_showed("The fork sensor saw"));
}

static void check_imu_is_not_calibrated(void) {
    struct calibration_data data;
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 1000);
    CHECK(!data.imu_fork.present);
    CHECK(imu_fork.calibration.rotation.matrix[0][0] == 1.0f);
}

static void bike_that_was_not_tilted_is_reported(void) {
    setup();
    tilt_ax = 20; // only noise
    tilt_az = G;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("Too flat"));
    check_imu_is_not_calibrated();
}

static void small_tilt_is_not_enough(void) {
    setup();
    tilt_ax = 640; // 9 degrees
    tilt_az = 4046;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("Too flat"));
}

static void tilt_of_11_degrees_is_enough(void) {
    struct calibration_data data;
    setup();
    tilt_ax = 782;
    tilt_az = 4021;
    CHECK(calibration_run(&ctx));
    CHECK(!fake_display_showed("Too flat"));
    CHECK(calibration_load(&data));
    CHECK(data.imu_fork.present);
}

// Presses: the usual four without tilting, 5 retry, 6 tilted
static void rider_forgetting_to_tilt(int press) {
    if (press == 6) {
        tilt_ax = G / 2;
        tilt_az = 3547;
    }
    rider(press > 4 ? 4 : press);
}
static void tilt_can_be_retried(void) {
    struct calibration_data data;
    setup();
    tilt_ax = 0;
    tilt_az = G;
    fake_on_press = rider_forgetting_to_tilt;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("Too flat"));
    CHECK(fake_display_showed("Calibrated"));
    CHECK(calibration_load(&data));
    CHECK(data.imu_fork.present);
    CHECK(data.imu_fork.rotation[0][0] > 0.99f);
}

static void rider_losing_imu_when_level(int press) {
    rider(press);
    imu_unplugged = press >= 3;
}
static void rider_losing_imu_when_tilted(int press) {
    rider(press);
    imu_unplugged = press >= 4;
}
static void lost_imu_is_reported_in_both_steps(void) {
    setup();
    fake_on_press = rider_losing_imu_when_level;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("The fork IMU doesn't"));
    check_imu_is_not_calibrated();

    fakes_reset();
    setup();
    fake_on_press = rider_losing_imu_when_tilted;
    fake_press_right = true;
    CHECK(calibration_run(&ctx));
    CHECK(fake_display_showed("The fork IMU doesn't"));
    check_imu_is_not_calibrated();
}

static void rider_repeating(int press) { rider((press - 1) % 4 + 1); }
static void full_card_does_not_show_ok(void) {
    struct calibration_data data;
    setup();
    fake_on_press = rider_repeating;
    fake_disk_space_left = 3;
    CHECK(!calibration_run(&ctx));
    CHECK(fake_display_showed("Card full or loose?"));
    CHECK(!fake_display_showed("Calibrated"));
    CHECK(!calibration_load(&data));
}

static void damaged_file_asks_for_calibration(void) {
    setup();
    CHECK(calibration_run(&ctx));
    fake_buttons_idle = true;
    CHECK(!calibration_check_needed(&ctx));
    fake_file_truncate("CALIBRATION", 20);
    CHECK(calibration_check_needed(&ctx));
}

static void no_calibration_file_means_not_ready(void) {
    setup();
    CHECK(!calibration_apply_to_sensors(&ctx));
}

void calibration_flow_tests(void) {
    RUN(complete_calibration_is_saved_and_applied);
    RUN(reversed_shock_survives_restart);
    RUN(no_calibration_file_means_not_ready);
    RUN(missing_fork_can_be_skipped);
    RUN(fork_lost_between_steps_can_be_skipped);
    RUN(missing_fork_can_be_retried);
    RUN(fork_that_lost_power_is_noticed);
    RUN(shock_that_does_not_move_is_reported);
    RUN(bike_that_was_not_tilted_is_reported);
    RUN(small_tilt_is_not_enough);
    RUN(tilt_of_11_degrees_is_enough);
    RUN(tilt_can_be_retried);
    RUN(lost_imu_is_reported_in_both_steps);
    RUN(full_card_does_not_show_ok);
    RUN(damaged_file_asks_for_calibration);
}
