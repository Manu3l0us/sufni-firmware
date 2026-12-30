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

// The as5600 library ignores I2C errors and waits forever on a stuck bus, so only its constants are used here.
#define AS5600_ADDRESS        0x36
#define AS5600_I2C_TIMEOUT_US 1000u
#define AS5600_REG_ZPOS       0x01
#define AS5600_REG_CONF_U     0x07
#define AS5600_REG_CONF_L     0x08
#define AS5600_REG_STATUS     0x0b
#define AS5600_REG_RAW_ANGLE  0x0c
#define AS5600_REG_ANGLE      0x0e

#define AS5600_STATUS_MASK      0x38 // magnet too strong, too weak, detected
#define AS5600_STATUS_MAGNET_OK 0x20

#define AS5600_WRITE_DELAY_MS 2 // the encoder needs time between writes to its position registers
#define START_ATTEMPTS        5
#define START_RETRY_DELAY_MS  20

// Fast and slow filter in the upper byte, output and hysteresis in the lower byte
#define CONF_U_MASK 0x1f
#define CONF_L_MASK 0x3c
// 0.55 ms step response delay, 0.03 RMS output noise. TODO: experiment with fast filter.
#define CONF_U_VALUE (FAST_FILTER_THRESHOLD_6_LSB << 2 | SLOW_FILTER_4x)
// PWM powers down the DAC, which we don't need. The hysteresis helps with those 1-quanta-high rapid spikes.
#define CONF_L_VALUE (OUTPUT_PWM << 4 | HYSTERESIS_2_LSB << 2)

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

static bool rotational_sensor_write_register(struct travel_sensor *sensor, uint8_t reg, uint8_t value) {
    uint8_t data[2] = {reg, value};

    return rotational_sensor_check_result(sensor,
                                          i2c_write_timeout_bounded_us(sensor->comm.i2c.instance, AS5600_ADDRESS, data,
                                                                       sizeof(data), false, AS5600_I2C_TIMEOUT_US),
                                          sizeof(data));
}

static bool rotational_sensor_read_angle(struct travel_sensor *sensor, uint8_t reg, uint16_t *angle) {
    uint8_t data[2];

    if (!rotational_sensor_read_registers(sensor, reg, data, sizeof(data))) {
        return false;
    }
    *angle = (uint16_t)((data[0] << 8 | data[1]) & 0x0fff);
    return true;
}

// Unlike the angles, the position registers are read one byte at a time.
static bool rotational_sensor_read_zero(struct travel_sensor *sensor, uint16_t *zero) {
    uint8_t high;
    uint8_t low;

    if (!rotational_sensor_read_registers(sensor, AS5600_REG_ZPOS, &high, 1) ||
        !rotational_sensor_read_registers(sensor, AS5600_REG_ZPOS + 1, &low, 1)) {
        return false;
    }
    *zero = (uint16_t)((high << 8 | low) & 0x0fff);
    return true;
}

static bool rotational_sensor_write_zero(struct travel_sensor *sensor, uint16_t zero) {
    uint16_t stored;

    if (!rotational_sensor_write_register(sensor, AS5600_REG_ZPOS, zero >> 8)) {
        return false;
    }
    sleep_ms(AS5600_WRITE_DELAY_MS);
    if (!rotational_sensor_write_register(sensor, AS5600_REG_ZPOS + 1, zero & 0xff)) {
        return false;
    }
    sleep_ms(AS5600_WRITE_DELAY_MS);
    return rotational_sensor_read_zero(sensor, &stored) && stored == zero;
}

static bool rotational_sensor_change_register(struct travel_sensor *sensor, uint8_t reg, uint8_t mask, uint8_t value) {
    uint8_t current;

    return rotational_sensor_read_registers(sensor, reg, &current, 1) &&
           rotational_sensor_write_register(sensor, reg, (current & ~mask) | value);
}

static bool rotational_sensor_configure(struct travel_sensor *sensor) {
    return rotational_sensor_write_zero(sensor, sensor->baseline) &&
           rotational_sensor_change_register(sensor, AS5600_REG_CONF_L, CONF_L_MASK, CONF_L_VALUE) &&
           rotational_sensor_change_register(sensor, AS5600_REG_CONF_U, CONF_U_MASK, CONF_U_VALUE);
}

// An encoder that lost power has forgotten its zero position. Write it back one byte per sample, because the encoder
// needs time between writes.
static void rotational_sensor_restore_zero(struct travel_sensor *sensor) {
    bool high_byte = sensor->zero_writes_pending != 1;

    if (rotational_sensor_write_register(sensor, high_byte ? AS5600_REG_ZPOS : AS5600_REG_ZPOS + 1,
                                         high_byte ? sensor->baseline >> 8 : sensor->baseline & 0xff)) {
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
    sensor->baseline = baseline;
    sensor->inverted = inverted;
    sensor->zero_writes_pending = 0;
    sensor->last_value = 0xffff;
    sensor->read_errors = 0;

    // A single bad contact shouldn't cost the whole recording.
    for (int attempt = 0; attempt < START_ATTEMPTS; attempt++) {
        if (attempt > 0) {
            sleep_ms(START_RETRY_DELAY_MS);
        }
        if (sensor->check_availability(sensor) && rotational_sensor_configure(sensor)) {
            return true;
        }
    }
    sensor->available = false;
    return false;
}

static uint16_t rotational_sensor_measure(struct travel_sensor *sensor) {
    uint16_t value;

    if (!sensor->available) {
        return 0xffff;
    }
    if (sensor->zero_writes_pending > 0) {
        rotational_sensor_restore_zero(sensor);
        return 0xffff;
    }
    if (!rotational_sensor_read_angle(sensor, AS5600_REG_ANGLE, &value)) {
        sensor->zero_writes_pending = 2;
        return 0xffff;
    }

    return sensor->inverted ? (4096 - value) & 0x0fff : value;
}

static void rotational_sensor_calibrate_expanded(struct travel_sensor *sensor) {
    uint16_t angle;

    sensor->baseline = 0xffff;
    if (sensor->check_availability(sensor) && rotational_sensor_read_angle(sensor, AS5600_REG_RAW_ANGLE, &angle) &&
        rotational_sensor_write_zero(sensor, angle)) {
        sensor->baseline = angle;
    }
}

static void rotational_sensor_calibrate_compressed(struct travel_sensor *sensor) {
    uint16_t zero;
    uint16_t angle;

    sensor->baseline = 0xffff;
    if (sensor->check_availability(sensor) && rotational_sensor_read_zero(sensor, &zero) &&
        rotational_sensor_read_angle(sensor, AS5600_REG_ANGLE, &angle)) {
        // We check rotation direction by comparing the measured value in a compressed
        // state to 2048. This value means 180 degrees, which would be impossible in a
        // triangle, so we know direction is reversed.
        sensor->baseline = zero;
        sensor->inverted = angle > 2048;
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
