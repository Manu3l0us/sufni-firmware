#include "test.h"

#include "../../src/fw/calibration_storage.h"
#include "ff.h"

#include <string.h>

#define TRAVEL_BYTES 7
#define IMU_BYTES    51

static const struct calibration_data saved = {
    .travel = {.fork_baseline = 0x1234, .fork_inverted = 1, .shock_baseline = 0x0567, .shock_inverted = 0},
    .imu_fork = {.present = true,
                 .gyro_bias = {1, -2, 3},
                 .accel_bias = {4, 5, -6},
                 .rotation = {{1, 0, 0}, {0, 0.5f, 0}, {0, 0, -1}},
                 .cal_temperature = -77},
};

// Calibration files already on SD cards must stay readable.
static void file_layout_is_unchanged(void) {
    const uint8_t old_file[TRAVEL_BYTES] = {'T', 0x34, 0x12, 1, 0x67, 0x05, 0};
    CHECK(calibration_save(&saved));
    CHECK_INT(fake_file_size("CALIBRATION"), TRAVEL_BYTES + IMU_BYTES);
    CHECK(memcmp(fake_file_data("CALIBRATION"), old_file, TRAVEL_BYTES) == 0);
    CHECK_INT(fake_file_data("CALIBRATION")[TRAVEL_BYTES], 'F');
    CHECK(memcmp(fake_file_data("CALIBRATION") + TRAVEL_BYTES + 1, saved.imu_fork.gyro_bias, 6) == 0);
    CHECK(memcmp(fake_file_data("CALIBRATION") + TRAVEL_BYTES + 7, saved.imu_fork.accel_bias, 6) == 0);
    CHECK(memcmp(fake_file_data("CALIBRATION") + TRAVEL_BYTES + 13, saved.imu_fork.rotation, 36) == 0);
    CHECK(memcmp(fake_file_data("CALIBRATION") + TRAVEL_BYTES + 49, &saved.imu_fork.cal_temperature, 2) == 0);
    CHECK_INT(fake_file_size("CALIB.TMP"), -1);
}

static void saved_values_are_loaded(void) {
    struct calibration_data data;
    CHECK(calibration_save(&saved));
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 0x1234);
    CHECK_INT(data.travel.fork_inverted, 1);
    CHECK_INT(data.travel.shock_baseline, 0x0567);
    CHECK_INT(data.travel.shock_inverted, 0);
    CHECK(!data.imu_frame.present);
    CHECK(data.imu_fork.present);
    CHECK(!data.imu_rear.present);
    CHECK(memcmp(data.imu_fork.gyro_bias, saved.imu_fork.gyro_bias, 6) == 0);
    CHECK(memcmp(data.imu_fork.accel_bias, saved.imu_fork.accel_bias, 6) == 0);
    CHECK(memcmp(data.imu_fork.rotation, saved.imu_fork.rotation, 36) == 0);
    CHECK_INT(data.imu_fork.cal_temperature, -77);
}

static void missing_or_foreign_file_is_rejected(void) {
    struct calibration_data data;
    CHECK(!calibration_load(&data));
    fake_file_put("CALIBRATION", "garbage", 7);
    CHECK(!calibration_load(&data));
}

static void truncated_file_is_rejected(void) {
    struct calibration_data data = {.travel.fork_baseline = 42};
    for (size_t len = 0; len < TRAVEL_BYTES + IMU_BYTES; len++) {
        if (len == TRAVEL_BYTES) {
            continue; // a complete travel-only file
        }
        fakes_reset();
        CHECK(calibration_save(&saved));
        fake_file_truncate("CALIBRATION", len);
        CHECK(!calibration_load(&data));
        CHECK_INT(data.travel.fork_baseline, 42);
    }
}

static void full_card_keeps_previous_calibration(void) {
    struct calibration_data data, other = saved;
    CHECK(calibration_save(&saved));
    other.travel.fork_baseline = 99;
    for (int space = 0; space < TRAVEL_BYTES + IMU_BYTES; space++) {
        fake_disk_space_left = space;
        CHECK(!calibration_save(&other));
        CHECK(calibration_load(&data));
        CHECK_INT(data.travel.fork_baseline, 0x1234);
    }
}

static void power_cut_while_replacing_is_recovered(void) {
    struct calibration_data data;
    CHECK(calibration_save(&saved));
    CHECK_INT(f_rename("CALIBRATION", "CALIB.TMP"), FR_OK); // old file removed, new one not yet renamed
    CHECK(calibration_load(&data));
    CHECK_INT(data.travel.fork_baseline, 0x1234);
    CHECK_INT(fake_file_size("CALIB.TMP"), -1);
}

void calibration_storage_tests(void) {
    RUN(file_layout_is_unchanged);
    RUN(saved_values_are_loaded);
    RUN(missing_or_foreign_file_is_rejected);
    RUN(truncated_file_is_rejected);
    RUN(full_card_keeps_previous_calibration);
    RUN(power_cut_while_replacing_is_recovered);
}
