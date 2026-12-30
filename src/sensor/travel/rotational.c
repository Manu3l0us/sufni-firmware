#include "hardware/gpio.h"
#include "hardware/i2c.h"

#include "../../util/i2c_safe.h"
#include "../fw/hardware_config.h"
#include "as5600.h"
#include "pico/error.h"
#include "pico/time.h"
#include "travel_sensor.h"
#include <stdint.h>

#define SENSOR_I2C_BAUDRATE      1000000u
#define I2C_RECOVERY_PULSE_COUNT 9u
#define I2C_RECOVERY_DELAY_US    5u

// The as5600 library ignores I2C errors and waits forever on a stuck bus, so everything that runs while riding uses
// these registers directly.
#define AS5600_ADDRESS        0x36
#define AS5600_I2C_TIMEOUT_US 1000u
#define AS5600_REG_ZPOS       0x01
#define AS5600_REG_STATUS     0x0b
#define AS5600_REG_ANGLE      0x0e

#define AS5600_STATUS_MASK      0x38 // magnet too strong, too weak, detected
#define AS5600_STATUS_MAGNET_OK 0x20

static bool rotational_sensor_recover_bus(struct travel_sensor *sensor) {
    return i2c_recover_bus(sensor->comm.i2c.instance, sensor->comm.i2c.sda_gpio, sensor->comm.i2c.scl_gpio,
                           SENSOR_I2C_BAUDRATE, I2C_RECOVERY_PULSE_COUNT, I2C_RECOVERY_DELAY_US);
}

static bool rotational_sensor_check_result(struct travel_sensor *sensor, int result, int expected) {
    if (result == PICO_ERROR_TIMEOUT) {
        rotational_sensor_recover_bus(sensor);
    }
    return result == expected;
}

static bool rotational_sensor_read_registers(struct travel_sensor *sensor, uint8_t reg, uint8_t *data, size_t size) {
    i2c_inst_t *i2c = sensor->comm.i2c.instance;

    return rotational_sensor_check_result(
               sensor, i2c_write_timeout_bounded_us(i2c, AS5600_ADDRESS, &reg, 1, false, AS5600_I2C_TIMEOUT_US), 1) &&
           rotational_sensor_check_result(
               sensor, i2c_read_timeout_bounded_us(i2c, AS5600_ADDRESS, data, size, false, AS5600_I2C_TIMEOUT_US),
               (int)size);
}

// An encoder that lost power has forgotten its zero position. Write it back one byte per sample, because the encoder
// needs time between writes.
static void rotational_sensor_restore_zero(struct travel_sensor *sensor) {
    uint8_t data[2] = {AS5600_REG_ZPOS, sensor->baseline >> 8};

    if (sensor->zero_writes_pending == 1) {
        data[0] = AS5600_REG_ZPOS + 1;
        data[1] = sensor->baseline & 0xff;
    }
    if (rotational_sensor_check_result(sensor,
                                       i2c_write_timeout_bounded_us(sensor->comm.i2c.instance, AS5600_ADDRESS, data, 2,
                                                                    false, AS5600_I2C_TIMEOUT_US),
                                       2)) {
        sensor->zero_writes_pending--;
    } else {
        sensor->zero_writes_pending = 2;
    }
}

static void rotational_sensor_init(struct travel_sensor *sensor) {
    i2c_init(sensor->comm.i2c.instance, SENSOR_I2C_BAUDRATE);
    gpio_set_function(sensor->comm.i2c.sda_gpio, GPIO_FUNC_I2C);
    gpio_set_function(sensor->comm.i2c.scl_gpio, GPIO_FUNC_I2C);
    gpio_pull_up(sensor->comm.i2c.sda_gpio);
    gpio_pull_up(sensor->comm.i2c.scl_gpio);
}

static bool rotational_sensor_check_availability(struct travel_sensor *sensor) {
    uint8_t status;

    sensor->available = rotational_sensor_read_registers(sensor, AS5600_REG_STATUS, &status, 1) &&
                        (status & AS5600_STATUS_MASK) == AS5600_STATUS_MAGNET_OK;
    return sensor->available;
}

static bool rotational_sensor_start(struct travel_sensor *sensor, uint16_t baseline, bool inverted) {
    if (!sensor->check_availability(sensor)) {
        return false;
    }

    sensor->baseline = baseline;
    sensor->inverted = inverted;
    sensor->zero_writes_pending = 0;
    sensor->last_value = 0xffff;
    sensor->read_errors = 0;

    as5600_set_start_position(sensor->comm.i2c.instance, baseline);
    // Power down tha DAC, we don't need it.
    as5600_conf_set_output(sensor->comm.i2c.instance, OUTPUT_PWM);
    // Helps with those 1-quanta-high rapid spikes.
    as5600_conf_set_hysteresis(sensor->comm.i2c.instance, HYSTERESIS_2_LSB);
    // 0.55 ms step response delay, 0.03 RMS output noise.
    as5600_conf_set_slow_filter(sensor->comm.i2c.instance, SLOW_FILTER_4x);
    // TODO: experiment with fast filter.
    as5600_conf_set_fast_filter_threshold(sensor->comm.i2c.instance, FAST_FILTER_THRESHOLD_6_LSB);
    return true;
}

static uint16_t rotational_sensor_measure(struct travel_sensor *sensor) {
    uint8_t data[2];

    if (!sensor->available) {
        return 0xffff;
    }
    if (sensor->zero_writes_pending > 0) {
        rotational_sensor_restore_zero(sensor);
        return 0xffff;
    }
    if (!rotational_sensor_read_registers(sensor, AS5600_REG_ANGLE, data, sizeof(data))) {
        sensor->zero_writes_pending = 2;
        return 0xffff;
    }

    uint16_t value = (uint16_t)((data[0] << 8 | data[1]) & 0x0fff);
    return sensor->inverted ? (4096 - value) & 0x0fff : value;
}

static void rotational_sensor_calibrate_expanded(struct travel_sensor *sensor) {
    sensor->baseline = 0xffff;

    if (sensor->check_availability(sensor)) {
        sensor->baseline = as5600_get_raw_angle(sensor->comm.i2c.instance);
        if (sensor->baseline == 0xffff) {
            return;
        }
        as5600_set_start_position(sensor->comm.i2c.instance, sensor->baseline);
    }
}

static void rotational_sensor_calibrate_compressed(struct travel_sensor *sensor) {
    sensor->baseline = 0xffff;
    if (sensor->check_availability(sensor)) {
        // We check rotation direction by comparing the measured value in a compressed
        // state to 2048. This value means 180 degrees, which would be impossible in a
        // triangle, so we know direction is reversed.
        sensor->baseline = as5600_get_start_position(sensor->comm.i2c.instance);
        sensor->inverted = as5600_get_scaled_angle(sensor->comm.i2c.instance) > 2048;
    }
}

#ifndef FORK_LINEAR
struct travel_sensor fork_sensor = {
    .comm.i2c = {FORK_I2C, FORK_PIN_SCL, FORK_PIN_SDA},
    .init = rotational_sensor_init,
    .check_availability = rotational_sensor_check_availability,
    .start = rotational_sensor_start,
    .calibrate_expanded = rotational_sensor_calibrate_expanded,
    .calibrate_compressed = rotational_sensor_calibrate_compressed,
    .measure = rotational_sensor_measure,
};
#endif

#ifndef SHOCK_LINEAR
struct travel_sensor shock_sensor = {
    .comm.i2c = {SHOCK_I2C, SHOCK_PIN_SCL, SHOCK_PIN_SDA},
    .init = rotational_sensor_init,
    .check_availability = rotational_sensor_check_availability,
    .start = rotational_sensor_start,
    .calibrate_expanded = rotational_sensor_calibrate_expanded,
    .calibrate_compressed = rotational_sensor_calibrate_compressed,
    .measure = rotational_sensor_measure,
};
#endif
