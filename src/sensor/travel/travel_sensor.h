#ifndef TRAVEL_SENSOR_H
#define TRAVEL_SENSOR_H

#include <hardware/i2c.h>
#include <stdbool.h>
#include <stdint.h>

union port {
    i2c_inst_t *i2c;
    uint gpio;
};

struct i2c_comm {
    i2c_inst_t *instance;
    uint scl_gpio;
    uint sda_gpio;
};

struct adc_comm {
    uint adc_num;
    uint gpio;
};

union comm {
    struct i2c_comm i2c;
    struct adc_comm adc;
};

struct travel_sensor {
    union comm comm;
    volatile bool available;
    uint16_t baseline;
    bool inverted;
    uint8_t zero_writes_pending; // rotational only: steps left to restore the zero position after a lost connection
    uint16_t last_value;         // last good value of the current session, 0xffff if there is none
    uint32_t read_errors;        // failed readings in the current session
    void (*init)(struct travel_sensor *sensor);
    bool (*check_availability)(struct travel_sensor *sensor);
    bool (*start)(struct travel_sensor *sensor, uint16_t baseline, bool inverted);
    void (*calibrate_expanded)(struct travel_sensor *sensor);
    void (*calibrate_compressed)(struct travel_sensor *sensor);
    uint16_t (*measure)(struct travel_sensor *sensor); // 0xffff if there is no valid reading
};

// Value to store for this sample. The app would read 0xffff as an angle, so a failed reading repeats the last good
// value and is counted.
static inline uint16_t travel_sensor_sample(struct travel_sensor *sensor) {
    uint16_t value = sensor->measure(sensor);

    if (value != 0xffff) {
        sensor->last_value = value;
        return value;
    }
    if (!sensor->available) {
        return 0xffff;
    }
    sensor->read_errors++;
    return sensor->last_value;
}

extern struct travel_sensor fork_sensor;
extern struct travel_sensor shock_sensor;

#endif // TRAVEL_SENSOR_H
