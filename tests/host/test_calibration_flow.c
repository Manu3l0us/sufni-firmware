// Runs the whole interactive calibration with an AS5600 fork, a linear shock sensor and a fork IMU.
#include "test.h"

#include "../../src/fw/calibration_flow.h"
#include "../../src/fw/calibration_storage.h"
#include "../../src/fw/hardware_config.h"
#include "../../src/fw/sensor_setup.h"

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
static int unplug_fork_at;
static bool shock_reversed;

static void read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    (void)imu;
    for (int i = 0; i < 6; i++) { raw[i] = 0; }
    raw[0] = step == 4 ? G / 2 : 0;
    raw[2] = step == 4 ? 3547 : G;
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
    if (press == unplug_fork_at) {
        fake_as5600[0].connected = false;
    }
}

static void setup(void) {
    step = 0;
    unplug_fork_at = 0;
    shock_reversed = false;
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
    CHECK(fake_display_showed("CAL OK"));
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

static void check_failed_fork_is_not_saved_as_success(void) {
    struct calibration_data data;
    bool finished = calibration_run(&ctx);
    bool bad_baseline = calibration_load(&data) && data.travel.fork_baseline == 0xffff;
    CHECK(!(finished && bad_baseline));
}

static void fork_missing_when_extended(void) {
    setup();
    unplug_fork_at = 1;
    check_failed_fork_is_not_saved_as_success();
}

static void fork_missing_when_compressed(void) {
    setup();
    unplug_fork_at = 2;
    check_failed_fork_is_not_saved_as_success();
}

static void no_calibration_file_means_not_ready(void) {
    setup();
    CHECK(!calibration_apply_to_sensors(&ctx));
}

void calibration_flow_tests(void) {
    RUN(complete_calibration_is_saved_and_applied);
    RUN(reversed_shock_survives_restart);
    RUN(no_calibration_file_means_not_ready);
    KNOWN_ISSUE(2, fork_missing_when_extended);
    KNOWN_ISSUE(2, fork_missing_when_compressed);
}
