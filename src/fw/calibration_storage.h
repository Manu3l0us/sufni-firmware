#ifndef CALIBRATION_STORAGE_H
#define CALIBRATION_STORAGE_H

#include <stdbool.h>
#include <stdint.h>

// Identifiers for calibration file sections
#define TRAVEL_MAGIC    'T'
#define IMU_FRAME_MAGIC 'I'
#define IMU_FORK_MAGIC  'F'
#define IMU_REAR_MAGIC  'R'

// Stored as baseline when a travel sensor was not calibrated
#define TRAVEL_NOT_CALIBRATED 0xffff

// Data structures for calibration storage

struct travel_cal_data {
    uint16_t fork_baseline;
    uint8_t fork_inverted;
    uint16_t shock_baseline;
    uint8_t shock_inverted;
};

struct imu_cal_data {
    bool present;
    int16_t gyro_bias[3];
    int16_t accel_bias[3];
    float rotation[3][3];
    int16_t cal_temperature;
};

struct calibration_data {
    struct travel_cal_data travel;
    struct imu_cal_data imu_frame;
    struct imu_cal_data imu_fork;
    struct imu_cal_data imu_rear;
};

// Load all calibration data from file
// Returns true on success. If the file is missing, cut off or invalid, returns false and leaves data unchanged.
bool calibration_load(struct calibration_data *data);

// Replace the calibration file. IMUs that are not present are left out.
// On failure the previous file is kept.
bool calibration_save(const struct calibration_data *data);

#endif // CALIBRATION_STORAGE_H
