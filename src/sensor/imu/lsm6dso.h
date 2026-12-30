#ifndef LSM6DSO_H
#define LSM6DSO_H

#include <stdbool.h>
#include <stdint.h>

struct imu_sensor;
struct imu_setting;

// Initialize hardware (SPI or I2C based on imu->protocol)
// Sets up GPIOs, resets sensor, checks WHO_AM_I, configures ODR/FS
// Sets imu->available = true on success, false on failure
void lsm6dso_init(struct imu_sensor *imu);

// Check if sensor responds (WHO_AM_I check)
bool lsm6dso_check_availability(struct imu_sensor *imu);

// Read raw 6-axis data: ax,ay,az,gx,gy,gz
bool lsm6dso_read_raw(struct imu_sensor *imu, int16_t raw[6]);

// Read temperature (raw 16-bit value, 256 LSB/degC, zero at 25degC)
bool lsm6dso_read_temperature(struct imu_sensor *imu, int16_t *value);

// Settings and filters for a sample rate
uint8_t lsm6dso_get_settings(const struct imu_sensor *imu, uint16_t sample_rate, struct imu_setting *settings);
bool lsm6dso_write_setting(struct imu_sensor *imu, struct imu_setting setting);

// Device specific constants
#define LSM6DSO_GYRO_TEMP_COEFF  0.328f // LSB/degC
#define LSM6DSO_ACCEL_TEMP_COEFF 0.41f  // LSB/degC
#define LSM6DSO_TEMP_SCALE       256.0f // LSB/degC
#define LSM6DS3_TEMP_SCALE       16.0f  // LSB/degC
#define LSM6DSO_TEMP_OFFSET      25.0f  // degC at 0

#endif // LSM6DSO_H