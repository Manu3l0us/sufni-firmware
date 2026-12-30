#include "test.h"

#include "../../src/sensor/imu/imu_sensor.h"
#include "../../src/sensor/imu/lsm6dso.h"
#include "hardware/i2c.h"

#include <string.h>

#define G 4096 // LSB per g at +-8 g

static int16_t raw_values[6];
static int16_t raw_temperature;
static bool temperature_fails;
static int temperature_reads;
static bool read_raw(struct imu_sensor *imu, int16_t raw[6]) {
    (void)imu;
    memcpy(raw, raw_values, sizeof(raw_values));
    return true;
}
static bool read_temperature(struct imu_sensor *imu, int16_t *value) {
    (void)imu;
    temperature_reads++;
    *value = raw_temperature;
    return !temperature_fails;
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
                             .read_temperature = lsm6dso_read_temperature,
                             .get_settings = lsm6dso_get_settings,
                             .write_setting = lsm6dso_write_setting,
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

static float celsius(struct imu_sensor *imu) {
    float value = -1000;
    CHECK(imu_sensor_get_temperature_celsius(imu, &value));
    return value;
}

static void set_temperature(int16_t raw) { memcpy(&fake_lsm6dso.regs[0x20], &raw, 2); }

static void lsm6ds3_is_detected(void) {
    struct imu_sensor imu = new_lsm6dso();
    float g[3];
    set_temperature(256);
    CHECK_NEAR(celsius(&imu), 26, 0.01);
    CHECK_INT(fake_i2c_baudrate[0], 1000000);

    fake_lsm6dso.id = 0x69;
    imu = new_lsm6dso();
    set_temperature(-32);
    CHECK_NEAR(celsius(&imu), 23, 0.01);
    CHECK_INT(fake_i2c_baudrate[0], 400000);
    fake_lsm6dso.accel_g[2] = 1;
    read_g(&imu, g);
    CHECK_NEAR(g[2], 1, 0.001);

    fake_lsm6dso.id = 0x33; // some other chip
    CHECK(!imu_sensor_init(&imu));
}

// Bandwidths that the registers select according to the data sheets
static float accel_cutoff_hz(void) {
    const uint8_t *regs = fake_lsm6dso.regs;
    CHECK_INT(regs[0x10] >> 4, 8); // 1.66 kHz
    if (fake_lsm6dso.id == 0x69) {
        static const float analog_hz[4] = {400, 200, 100, 50};
        return regs[0x13] & 0x80 ? analog_hz[regs[0x10] & 3] : 400;
    }
    static const float divider[8] = {4, 10, 20, 45, 100, 200, 400, 800};
    return 1667 / (regs[0x10] & 2 ? divider[regs[0x17] >> 5] : 2);
}
static float gyro_cutoff_hz(void) {
    const uint8_t *regs = fake_lsm6dso.regs;
    if (fake_lsm6dso.id == 0x69) {
        static const float hz[9] = {0, 4.2f, 8.3f, 16.6f, 33.4f, 66.7f, 135.9f, 295.4f, 1057};
        return hz[regs[0x11] >> 4];
    }
    static const float hz[8] = {304.2f, 220.7f, 166.6f, 453.2f, 99.6f, 49.8f, 25.1f, 12.5f};
    CHECK_INT(regs[0x11] >> 4, 8);
    return regs[0x13] & 2 ? hz[regs[0x15] & 7] : 1108;
}

static void filters_follow_the_sample_rate(void) {
    static const uint16_t rates[] = {50, 100, 200, 400, 500, 1000};
    struct imu_sensor imu = new_lsm6dso();
    CHECK_NEAR(accel_cutoff_hz(), 83, 1); // the default is 200 Hz
    CHECK_NEAR(gyro_cutoff_hz(), 99.6, 0.1);
    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        imu_sensor_start(&imu, rates[i]);
        CHECK(accel_cutoff_hz() <= rates[i] / 2.0f && accel_cutoff_hz() >= rates[i] / 8.0f);
        CHECK(gyro_cutoff_hz() <= rates[i] / 2.0f + 0.2f && gyro_cutoff_hz() >= rates[i] / 8.0f);
    }
}

static void lsm6ds3_filters_follow_the_sample_rate(void) {
    static const uint16_t rates[] = {100, 200, 400, 1000};
    fake_lsm6dso.id = 0x69;
    struct imu_sensor imu = new_lsm6dso();
    for (size_t i = 0; i < sizeof(rates) / sizeof(rates[0]); i++) {
        imu_sensor_start(&imu, rates[i]);
        CHECK(accel_cutoff_hz() <= rates[i] / 2.0f);
        if (rates[i] < 1000) { // no gyroscope rate suits 1000 Hz
            CHECK(gyro_cutoff_hz() <= rates[i] * 0.75f);
        }
    }
}

static void failed_readings_repeat_the_last_value(void) {
    struct imu_sensor imu = new_lsm6dso();
    float g[3];
    imu_sensor_start(&imu, 200);
    fake_lsm6dso.accel_g[2] = 1;
    read_g(&imu, g);
    CHECK_INT(imu.read_errors, 0);
    fake_lsm6dso.connected = false;
    for (int i = 0; i < 5; i++) {
        read_g(&imu, g);
        CHECK_NEAR(g[2], 1, 0.001);
    }
    CHECK_INT(imu.read_errors, 5);
    imu_sensor_start(&imu, 200);
    CHECK_INT(imu.read_errors, 0);
}

static void sensor_recovers_after_losing_power(void) {
    struct imu_sensor imu = new_lsm6dso();
    uint8_t regs[sizeof(fake_lsm6dso.regs)];
    float g[3];
    imu_sensor_start(&imu, 200);
    memcpy(regs, fake_lsm6dso.regs, sizeof(regs));
    fake_lsm6dso.accel_g[2] = 1;
    read_g(&imu, g);

    fake_lsm6dso.connected = false;
    memset(fake_lsm6dso.regs, 0, sizeof(fake_lsm6dso.regs));
    for (int i = 0; i < 4; i++) { read_g(&imu, g); }
    fake_lsm6dso.connected = true;
    fake_lsm6dso.accel_g[2] = 2;
    for (int i = 0; i < 10; i++) { read_g(&imu, g); }
    CHECK_NEAR(g[2], 2, 0.001);
    CHECK(memcmp(regs, fake_lsm6dso.regs, sizeof(regs)) == 0);
    CHECK(imu.read_errors >= 4 && imu.read_errors <= 12);
}

static void frozen_sensor_is_set_up_again(void) {
    struct imu_sensor imu = new_lsm6dso();
    float g[3];
    imu_sensor_start(&imu, 200);
    fake_lsm6dso.regs[0x11] = 0; // the simulated values never change, like those of a sensor after a reset
    fake_lsm6dso.accel_g[2] = 1;
    for (int i = 0; i < 9; i++) { read_g(&imu, g); }
    CHECK_INT(imu.read_errors, 0);
    for (int i = 0; i < 6; i++) { read_g(&imu, g); }
    CHECK_INT(imu.read_errors, 6);
    CHECK_INT(fake_lsm6dso.regs[0x11], 0x88);
    fake_lsm6dso.accel_g[2] = 2;
    read_g(&imu, g);
    CHECK_NEAR(g[2], 2, 0.001);
}

static void temperature_is_read_once_a_second(void) {
    struct imu_sensor imu = new_imu();
    int16_t v[6];
    float value;
    imu.read_temperature = read_temperature;
    imu.temp_scale = 10.0f;
    imu.gyro_temp_coeff = 1.0f;
    raw_temperature = 100; // 10 degrees above calibration
    set_raw(0, 0, G, 50, 0, 0);
    imu_sensor_start(&imu, 200);
    temperature_reads = 0;
    for (int i = 0; i < 1000; i++) {
        temperature_fails = i > 300; // the last good value stays in use
        imu_sensor_read(&imu, &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]);
        CHECK_INT(v[3], 40);
    }
    CHECK_INT(temperature_reads, 5);
    CHECK(!imu_sensor_get_temperature_celsius(&imu, &value));
    CHECK(!imu_sensor_calibrate_stationary(&imu));
    temperature_fails = false;
}

void imu_tests(void) {
    RUN(uncalibrated_values_pass_through);
    RUN(bias_and_temperature_are_compensated);
    RUN(calibration_finds_mounting_orientation);
    RUN(large_hits_are_clamped);
    RUN(lsm6dso_reads_one_g_at_rest);
    RUN(lsm6dso_hits_stop_at_full_scale);
    RUN(lsm6ds3_is_detected);
    RUN(filters_follow_the_sample_rate);
    RUN(lsm6ds3_filters_follow_the_sample_rate);
    RUN(failed_readings_repeat_the_last_value);
    RUN(sensor_recovers_after_losing_power);
    RUN(frozen_sensor_is_set_up_again);
    RUN(temperature_is_read_once_a_second);
}
