#include "test.h"

#include "../../src/sensor/imu/imu_sensor.h"
#include "../../src/sensor/imu/lsm6dso.h"
#include "hardware/i2c.h"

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
    set_raw(-7 * G, -7 * G, 0, -30000, -30000, 0);
    imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
    CHECK_INT(v[0], INT16_MIN);
    CHECK_INT(v[3], INT16_MIN);
}

static struct imu_sensor new_lsm6dso(void) {
    struct imu_sensor imu = {.protocol = IMU_PROTOCOL_I2C,
                             .comm.i2c = {i2c0, 0x6b, 8, 9},
                             .calibration = IMU_CALIBRATION_DEFAULT,
                             .init = lsm6dso_init,
                             .check_availability = lsm6dso_check_availability,
                             .read_raw = lsm6dso_read_raw,
                             .temperature_celsius = lsm6dso_temperature_celsius,
                             .temp_scale = LSM6DSO_TEMP_SCALE,
                             .temp_offset = LSM6DSO_TEMP_OFFSET};
    CHECK(imu_sensor_init(&imu));
    return imu;
}

// Reads the acceleration in g, using the scale that is stored in recordings.
static void read_g(struct imu_sensor *imu, float g[3]) {
    int16_t a[3], unused[3];
    imu_sensor_read(imu, &a[0], &a[1], &a[2], &unused[0], &unused[1], &unused[2]);
    for (int i = 0; i < 3; i++) { g[i] = a[i] / imu->accel_lsb_per_g; }
}

static void lsm6dso_reads_one_g_at_rest(void) {
    struct imu_sensor imu = new_lsm6dso();
    float g[3];
    fake_lsm6dso.accel_g[2] = 1;
    read_g(&imu, g);
    CHECK_NEAR(g[0], 0, 0.001);
    CHECK_NEAR(g[2], 1, 0.001);
}

static void lsm6dso_hits_stop_at_full_scale(void) {
    struct imu_sensor imu = new_lsm6dso();
    const float c = 0.70710678f;
    float g[3];
    fake_lsm6dso.accel_g[2] = 7;
    read_g(&imu, g);
    CHECK_NEAR(g[2], 7, 0.01);
    fake_lsm6dso.accel_g[2] = 12; // beyond the sensor's own range
    read_g(&imu, g);
    CHECK_NEAR(g[2], 8, 0.01);

    // 9.9 g along one bike axis, although neither sensor axis is at its limit
    imu.calibration.rotation = (struct imu_rotation){.matrix = {{c, c, 0}, {-c, c, 0}, {0, 0, 1}}};
    fake_lsm6dso.accel_g[0] = fake_lsm6dso.accel_g[1] = 7;
    read_g(&imu, g);
    CHECK_NEAR(g[0], 8, 0.01);
}

static void set_temperature(int16_t raw) { memcpy(&fake_lsm6dso.regs[0x20], &raw, 2); }

static void lsm6ds3_is_detected(void) {
    struct imu_sensor imu = new_lsm6dso();
    float g[3];
    set_temperature(256);
    CHECK_NEAR(imu_sensor_get_temperature_celsius(&imu), 26, 0.01);
    CHECK_INT(fake_i2c_baudrate[0], 1000000);

    fake_lsm6dso.id = 0x69;
    imu = new_lsm6dso();
    set_temperature(-32);
    CHECK_NEAR(imu_sensor_get_temperature_celsius(&imu), 23, 0.01);
    CHECK_INT(fake_i2c_baudrate[0], 400000);
    fake_lsm6dso.accel_g[2] = 1;
    read_g(&imu, g);
    CHECK_NEAR(g[2], 1, 0.001);

    fake_lsm6dso.id = 0x33; // some other chip
    CHECK(!imu_sensor_init(&imu));
}

void imu_tests(void) {
    RUN(uncalibrated_values_pass_through);
    RUN(bias_and_temperature_are_compensated);
    RUN(calibration_finds_mounting_orientation);
    RUN(large_hits_are_clamped);
    RUN(lsm6dso_reads_one_g_at_rest);
    RUN(lsm6dso_hits_stop_at_full_scale);
    RUN(lsm6ds3_is_detected);
}
