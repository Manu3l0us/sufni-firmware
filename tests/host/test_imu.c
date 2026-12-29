#include "test.h"

#include "../../src/sensor/imu/imu_sensor.h"

#include <string.h>

#define G 4096 // LSB per g at +-8 g

static int16_t raw_values[6];
static int16_t raw_temperature;
static void read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    (void)imu;
    memcpy(raw, raw_values, sizeof(raw_values));
}
static int16_t read_temperature(struct imu_sensor *imu) {
    (void)imu;
    return raw_temperature;
}
static void set_raw(int ax, int ay, int az, int gx, int gy, int gz) {
    int values[6] = {ax, ay, az, gx, gy, gz};
    for (int i = 0; i < 6; i++) { raw_values[i] = (int16_t)values[i]; }
}

static struct imu_sensor new_imu(void) {
    return (struct imu_sensor){.available = true, .read_raw = read_raw, .calibration = IMU_CALIBRATION_DEFAULT};
}

static void uncalibrated_values_pass_through(void) {
    struct imu_sensor imu = new_imu();
    int16_t v[6];
    set_raw(1, -2, 3, -4, 5, -32768);
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    for (int i = 0; i < 6; i++) { CHECK_INT(v[i], raw_values[i]); }
}

static void bias_and_temperature_are_compensated(void) {
    struct imu_sensor imu = new_imu();
    int16_t v[6];
    imu.calibration.gyro_bias[0] = 10;
    imu.calibration.accel_bias[1] = 20;
    imu.calibration.cal_temperature = 100;
    imu.read_temperature = read_temperature;
    imu.temp_scale = 10.0f;
    imu.gyro_temp_coeff = 3.0f;
    raw_temperature = 120; // 2 degrees above calibration
    set_raw(0, 120, 0, 116, 0, 0);
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    CHECK_INT(v[1], 100);
    CHECK_INT(v[3], 100);
}

// Sensor mounted with X pointing down and Z pointing forward.
static void calibration_finds_mounting_orientation(void) {
    struct imu_sensor imu = new_imu();
    int16_t v[6];
    set_raw(-G, 0, 0, 7, 8, 9);
    imu_sensor_calibrate_stationary(&imu);
    set_raw((int)(-G * 0.866), 0, G / 2, 7, 8, 9); // front up 30 degrees
    imu_sensor_calibrate_tilted(&imu);

    set_raw(-G, 0, 0, 7, 8, 9); // level again
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    CHECK_NEAR(v[0], 0, 5);
    CHECK_NEAR(v[1], 0, 5);
    CHECK_NEAR(v[2], G, 5);
    CHECK_INT(v[3], 0);
    CHECK_INT(v[4], 0);
    CHECK_INT(v[5], 0);

    set_raw(-G, 0, G, 7, 8, 9); // accelerating forward at 1 g
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    CHECK_NEAR(v[0], G, 5);
    CHECK_NEAR(v[2], G, 5);
}

// 7 g on two axes of a sensor mounted at 45 degrees is 9.9 g on one bike axis, more than int16 can hold at +-8 g.
static void large_hits_are_clamped(void) {
    struct imu_sensor imu = new_imu();
    int16_t v[6];
    const float c = 0.70710678f;
    imu.calibration.rotation = (struct imu_rotation){.matrix = {{c, c, 0}, {-c, c, 0}, {0, 0, 1}}};
    set_raw(7 * G, 7 * G, 0, 30000, 30000, 0);
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    CHECK_INT(v[0], INT16_MAX);
    CHECK_INT(v[3], INT16_MAX);
}

void imu_tests(void) {
    RUN(uncalibrated_values_pass_through);
    RUN(bias_and_temperature_are_compensated);
    RUN(calibration_finds_mounting_orientation);
    KNOWN_ISSUE(4, large_hits_are_clamped);
}
