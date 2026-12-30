#include "imu_sensor.h"
#include <math.h>
#include <pico/stdlib.h>
#include <stdlib.h>
#include <string.h>

bool imu_sensor_init(struct imu_sensor *imu) {
    if (imu->init) {
        imu->init(imu);
    }
    return imu->available;
}

bool imu_sensor_available(struct imu_sensor *imu) {
    if (imu->check_availability) {
        return imu->check_availability(imu);
    }
    return false;
}

void imu_sensor_start(struct imu_sensor *imu, uint16_t sample_rate) {
    imu->sample_rate = sample_rate;
    imu->read_errors = 0;
    imu->settings_pending = 0;
    imu->identical_readings = 0;
    imu->temperature_wait = 0;
    imu->temperature_diff = 0.0f;
    memset(imu->last_values, 0, sizeof(imu->last_values));

    if (imu->get_settings) {
        imu->settings_count = imu->get_settings(imu, sample_rate, imu->settings);
        for (uint8_t i = 0; i < imu->settings_count; i++) { imu->write_setting(imu, imu->settings[i]); }
    }
}

#define MAX_IDENTICAL_READINGS 10

static bool all_equal(const int16_t values[3], int16_t expected) {
    return values[0] == expected && values[1] == expected && values[2] == expected;
}

static bool read_valid_raw(struct imu_sensor *imu, int16_t raw[6]) {
    if (!imu->read_raw || !imu->read_raw(imu, raw)) {
        return false;
    }
    // A working accelerometer has some noise on every axis. All zeros mean that the sensor is switched off, and an
    // unplugged SPI sensor reads as all zeros or all ones.
    return !all_equal(raw, 0) && !all_equal(raw, -1);
}

// A switched off sensor can also keep repeating its last values. With noise on six axes, a working one never does.
static bool is_frozen(struct imu_sensor *imu, const int16_t raw[6]) {
    if (memcmp(raw, imu->last_raw, sizeof(imu->last_raw)) != 0) {
        memcpy(imu->last_raw, raw, sizeof(imu->last_raw));
        imu->identical_readings = 1;
    } else if (imu->identical_readings < MAX_IDENTICAL_READINGS) {
        imu->identical_readings++;
    }
    return imu->identical_readings >= MAX_IDENTICAL_READINGS;
}

// A sensor that lost power, for example through a loose cable, comes back switched off. This runs in the sampling
// interrupt, so it only writes one setting per sample.
static void restore_next_setting(struct imu_sensor *imu) {
    if (imu->settings_pending == 0) {
        imu->settings_pending = imu->settings_count;
    }
    if (imu->settings_pending > 0 &&
        imu->write_setting(imu, imu->settings[imu->settings_count - imu->settings_pending])) {
        imu->settings_pending--;
        imu->identical_readings = 0;
    }
}

// Reads the temperature about once a second. It changes slowly, and the bus is shared with the fork sensor.
static void update_temperature_diff(struct imu_sensor *imu) {
    int16_t value;

    if (!imu->read_temperature || imu->temp_scale <= 0.0f) {
        return;
    }
    if (imu->temperature_wait > 0) {
        imu->temperature_wait--;
        return;
    }
    if (imu->read_temperature(imu, &value)) {
        imu->temperature_diff = (float)(value - imu->calibration.cal_temperature) / imu->temp_scale;
    }
    imu->temperature_wait = imu->sample_rate;
}

// Rotation can combine several axes into a value beyond int16. A plain cast would flip its sign.
static int16_t clamp_to_int16(float value) {
    if (value >= INT16_MAX) {
        return INT16_MAX;
    }
    if (value <= INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)value;
}

void imu_sensor_read(struct imu_sensor *imu, int16_t *ax, int16_t *ay, int16_t *az, int16_t *gx, int16_t *gy,
                     int16_t *gz) {
    int16_t raw[6];
    int16_t *last = imu->last_values;

    if (imu->settings_pending > 0 || !read_valid_raw(imu, raw) || (imu->settings_count > 0 && is_frozen(imu, raw))) {
        imu->read_errors++;
        restore_next_setting(imu);
        *ax = last[0], *ay = last[1], *az = last[2];
        *gx = last[3], *gy = last[4], *gz = last[5];
        return;
    }
    update_temperature_diff(imu);

    // Apply temperature-compensated bias
    float a[3], g[3];
    for (int i = 0; i < 3; i++) {
        a[i] = raw[i] - imu->calibration.accel_bias[i] - imu->accel_temp_coeff * imu->temperature_diff;
        g[i] = raw[3 + i] - imu->calibration.gyro_bias[i] - imu->gyro_temp_coeff * imu->temperature_diff;
    }

    // Apply rotation matrix: bike = R x sensor
    float (*R)[3] = imu->calibration.rotation.matrix;

    for (int i = 0; i < 3; i++) {
        last[i] = clamp_to_int16(R[i][0] * a[0] + R[i][1] * a[1] + R[i][2] * a[2]);
        last[3 + i] = clamp_to_int16(R[i][0] * g[0] + R[i][1] * g[1] + R[i][2] * g[2]);
    }
    *ax = last[0], *ay = last[1], *az = last[2];
    *gx = last[3], *gy = last[4], *gz = last[5];
}

bool imu_sensor_get_temperature_celsius(struct imu_sensor *imu, float *celsius) {
    int16_t raw;
    if (!imu->read_temperature || imu->temp_scale <= 0.0f || !imu->read_temperature(imu, &raw)) {
        return false;
    }
    *celsius = imu->temp_offset + (float)raw / imu->temp_scale;
    return true;
}

// Calibration

static void normalize(float *v, float *out) {
    float mag = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    if (mag > 0.0001f) {
        out[0] = v[0] / mag;
        out[1] = v[1] / mag;
        out[2] = v[2] / mag;
    } else {
        out[0] = 0;
        out[1] = 0;
        out[2] = 0;
    }
}

static float dot_product(float *a, float *b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

static void cross_product(float *a, float *b, float *out) {
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

static void build_rotation_matrix(float g_sensor[3], float f_sensor[3], struct imu_rotation *rot) {
    // g_sensor = gravity vector in sensor frame (points UP in bike frame)
    // f_sensor = forward acceleration in sensor frame (points FORWARD in bike frame)

    // Normalize gravity -> this is bike's Z axis in sensor coords
    float z[3];
    normalize(g_sensor, z);

    // Remove Z component from forward vector, normalize -> bike's X axis
    float x[3];
    float dot_fz = dot_product(f_sensor, z);
    for (int i = 0; i < 3; i++) { x[i] = f_sensor[i] - dot_fz * z[i]; }
    normalize(x, x);

    // Y = Z x X (cross product) -> bike's Y axis (left)
    float y[3];
    cross_product(z, x, y);
    // Already normalized since Z and X are orthonormal

    // Build rotation matrix (rows are basis vectors)
    // Row 0 = X (forward), Row 1 = Y (left), Row 2 = Z (up)
    for (int i = 0; i < 3; i++) {
        rot->matrix[0][i] = x[i];
        rot->matrix[1][i] = y[i];
        rot->matrix[2][i] = z[i];
    }
}

#define CALIBRATION_SAMPLES      100
#define MAX_FAILED_READS         10
#define MIN_CALIBRATION_TILT_DEG 10.0f

// Averages the readings of a sensor that isn't moving. Returns false if too many of them failed.
static bool average_readings(struct imu_sensor *imu, float average[6]) {
    int32_t sum[6] = {0};
    int good = 0;

    for (int i = 0; i < CALIBRATION_SAMPLES; i++) {
        int16_t raw[6];
        if (read_valid_raw(imu, raw)) {
            for (int j = 0; j < 6; j++) { sum[j] += raw[j]; }
            good++;
        }
        sleep_ms(10);
    }

    if (good < CALIBRATION_SAMPLES - MAX_FAILED_READS) {
        return false;
    }
    for (int j = 0; j < 6; j++) { average[j] = sum[j] / (float)good; }
    return true;
}

bool imu_sensor_calibrate_stationary(struct imu_sensor *imu) {
    float average[6];

    // Record temperature at start of calibration
    if (imu->read_temperature && !imu->read_temperature(imu, &imu->calibration.cal_temperature)) {
        return false;
    }

    if (!average_readings(imu, average)) {
        return false;
    }
    for (int i = 0; i < 3; i++) {
        imu->g_sensor[i] = average[i]; // gravity vector, will be normalized later
        imu->calibration.gyro_bias[i] = (int16_t)average[3 + i];
    }
    return true;
}

static float angle_between_deg(float *a, float *b) {
    float cross[3];
    cross_product(a, b, cross);
    return atan2f(sqrtf(dot_product(cross, cross)), dot_product(a, b)) * 180.0f / (float)M_PI;
}

enum imu_tilt_result imu_sensor_calibrate_tilted(struct imu_sensor *imu) {
    // Sample gravity while bike is tilted front-up
    float tilted[6];
    if (!average_readings(imu, tilted)) {
        return IMU_TILT_READ_FAILED;
    }

    // Without a clear tilt, the forward direction would be calculated from noise.
    if (angle_between_deg(imu->g_sensor, tilted) < MIN_CALIBRATION_TILT_DEG) {
        return IMU_TILT_TOO_SMALL;
    }

    // When front is up, accelerometer reaction tilts forward
    // Difference (tilted - level) points forward
    float f_sensor[3];
    for (int i = 0; i < 3; i++) { f_sensor[i] = tilted[i] - imu->g_sensor[i]; }

    build_rotation_matrix(imu->g_sensor, f_sensor, &imu->calibration.rotation);
    return IMU_TILT_OK;
}

#define LEVEL_THRESHOLD_DEG      5.0f
#define STATIONARY_THRESHOLD_DPS 10.0f
#define ACCEL_THRESHOLD_G        0.05f
#define INTERPRET_SAMPLES        16

// Debug interpretation
// Samples a short number of samples
// Interpretation is valid for a static bike and falls apart when riding due to outside forces
// Helps to validate sensor implementation, orientation, sensitivity, etc.

void imu_sensor_interpret(struct imu_sensor *imu, struct imu_interpretation *result) {
    int32_t ax_sum = 0, ay_sum = 0, az_sum = 0;
    int32_t gx_sum = 0, gy_sum = 0, gz_sum = 0;

    for (int i = 0; i < INTERPRET_SAMPLES; i++) {
        int16_t ax, ay, az, gx, gy, gz;
        imu_sensor_read(imu, &ax, &ay, &az, &gx, &gy, &gz);
        ax_sum += ax;
        ay_sum += ay;
        az_sum += az;
        gx_sum += gx;
        gy_sum += gy;
        gz_sum += gz;
        sleep_ms(10);
    }

    float ax_avg = ax_sum / (float)INTERPRET_SAMPLES;
    float ay_avg = ay_sum / (float)INTERPRET_SAMPLES;
    float az_avg = az_sum / (float)INTERPRET_SAMPLES;
    float gx_avg = gx_sum / (float)INTERPRET_SAMPLES;
    float gy_avg = gy_sum / (float)INTERPRET_SAMPLES;
    float gz_avg = gz_sum / (float)INTERPRET_SAMPLES;

    // Convert acceleration to g units
    result->accel_forward_g = ax_avg / imu->accel_lsb_per_g;
    result->accel_left_g = ay_avg / imu->accel_lsb_per_g;
    result->accel_up_g = az_avg / imu->accel_lsb_per_g;

    // Calculate pitch and roll from accelerometer
    // pitch = atan2(ax, az) - positive = front up
    // roll = atan2(ay, az) - positive = tilted right
    float pitch_rad = atan2f(ax_avg, az_avg);
    float roll_rad = atan2f(ay_avg, az_avg);
    result->pitch_deg = pitch_rad * 180.0f / (float)M_PI;
    result->roll_deg = roll_rad * 180.0f / (float)M_PI;

    // Convert gyro to degrees per second
    result->roll_rate_dps = gx_avg / imu->gyro_lsb_per_dps;  // rotation around X (forward)
    result->pitch_rate_dps = gy_avg / imu->gyro_lsb_per_dps; // rotation around Y (left)
    result->yaw_rate_dps = gz_avg / imu->gyro_lsb_per_dps;   // rotation around Z (up)

    // Determine pitch state
    if (result->pitch_deg > LEVEL_THRESHOLD_DEG) {
        result->pitch_state = IMU_PITCH_FRONT_UP;
    } else if (result->pitch_deg < -LEVEL_THRESHOLD_DEG) {
        result->pitch_state = IMU_PITCH_FRONT_DOWN;
    } else {
        result->pitch_state = IMU_PITCH_LEVEL;
    }

    // Determine roll state
    if (result->roll_deg > LEVEL_THRESHOLD_DEG) {
        result->roll_state = IMU_ROLL_RIGHT;
    } else if (result->roll_deg < -LEVEL_THRESHOLD_DEG) {
        result->roll_state = IMU_ROLL_LEFT;
    } else {
        result->roll_state = IMU_ROLL_LEVEL;
    }

    // Detect rotation
    result->is_rotating = fabsf(result->roll_rate_dps) > STATIONARY_THRESHOLD_DPS ||
                          fabsf(result->pitch_rate_dps) > STATIONARY_THRESHOLD_DPS ||
                          fabsf(result->yaw_rate_dps) > STATIONARY_THRESHOLD_DPS;

    // Detect horizontal acceleration (movement)
    float horiz_accel =
        sqrtf(result->accel_forward_g * result->accel_forward_g + result->accel_left_g * result->accel_left_g);
    result->is_accelerating = horiz_accel > ACCEL_THRESHOLD_G;
}