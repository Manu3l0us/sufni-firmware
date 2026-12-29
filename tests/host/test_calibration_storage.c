#include "test.h"

#include "../../src/fw/calibration_storage.h"

#include <string.h>

#define TRAVEL_BYTES 7
#define IMU_BYTES    51

static const struct travel_cal_data travel = {
    .fork_baseline = 0x1234, .fork_inverted = 1, .shock_baseline = 0x0567, .shock_inverted = 0};
static const struct imu_cal_data imu = {.present = true,
                                        .gyro_bias = {1, -2, 3},
                                        .accel_bias = {4, 5, -6},
                                        .rotation = {{1, 0, 0}, {0, 0.5f, 0}, {0, 0, -1}},
                                        .cal_temperature = -77};

// Calibration files already on SD cards must stay readable.
static void file_layout_is_unchanged(void) {
    const uint8_t old_file[TRAVEL_BYTES] = {'T', 0x34, 0x12, 1, 0x67, 0x05, 0};
    CHECK(calibration_create_with_travel(&travel));
    CHECK_INT(fake_file_size("CALIBRATION"), TRAVEL_BYTES);
    CHECK(memcmp(fake_file_data("CALIBRATION"), old_file, TRAVEL_BYTES) == 0);
    CHECK(calibration_append_imu(IMU_FORK_MAGIC, &imu));
    CHECK_INT(fake_file_size("CALIBRATION"), TRAVEL_BYTES + IMU_BYTES);
    CHECK_INT(fake_file_data("CALIBRATION")[TRAVEL_BYTES], 'F');
}

static void saved_values_are_loaded(void) {
    struct calibration_data data;
    CHECK(!calibration_file_exists());
    CHECK(calibration_create_with_travel(&travel));
    CHECK(calibration_append_imu(IMU_FORK_MAGIC, &imu));
    CHECK(calibration_file_exists());
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 0x1234);
    CHECK_INT(data.travel.fork_inverted, 1);
    CHECK_INT(data.travel.shock_baseline, 0x0567);
    CHECK_INT(data.travel.shock_inverted, 0);
    CHECK(!data.imu_frame.present);
    CHECK(data.imu_fork.present);
    CHECK(!data.imu_rear.present);
    CHECK(memcmp(data.imu_fork.gyro_bias, imu.gyro_bias, sizeof(imu.gyro_bias)) == 0);
    CHECK(memcmp(data.imu_fork.accel_bias, imu.accel_bias, sizeof(imu.accel_bias)) == 0);
    CHECK(memcmp(data.imu_fork.rotation, imu.rotation, sizeof(imu.rotation)) == 0);
    CHECK_INT(data.imu_fork.cal_temperature, -77);
}

static void missing_or_foreign_file_is_rejected(void) {
    struct calibration_data data;
    CHECK(!calibration_load(&data));
    fake_file_put("CALIBRATION", "garbage", 7);
    CHECK(!calibration_load(&data));
}

static void truncated_file_is_rejected(void) {
    struct calibration_data data;
    for (size_t len = 0; len < TRAVEL_BYTES + IMU_BYTES; len++) {
        if (len == TRAVEL_BYTES) {
            continue; // a complete travel-only file
        }
        fakes_reset();
        calibration_create_with_travel(&travel);
        calibration_append_imu(IMU_FORK_MAGIC, &imu);
        fake_file_truncate("CALIBRATION", len);
        bool rejected = !calibration_load(&data);
        CHECK(rejected);
        if (!rejected) {
            return; // one report is enough
        }
    }
}

static void full_card_is_reported(void) {
    fake_disk_space_left = 3;
    CHECK(!calibration_create_with_travel(&travel));
    fakes_reset();
    CHECK(calibration_create_with_travel(&travel));
    fake_disk_space_left = 10;
    CHECK(!calibration_append_imu(IMU_FORK_MAGIC, &imu));
}

void calibration_storage_tests(void) {
    RUN(file_layout_is_unchanged);
    RUN(saved_values_are_loaded);
    RUN(missing_or_foreign_file_is_rejected);
    KNOWN_ISSUE(10, truncated_file_is_rejected);
    KNOWN_ISSUE(10, full_card_is_reported);
}
