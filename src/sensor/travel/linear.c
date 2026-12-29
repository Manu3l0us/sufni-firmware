#include "hardware/adc.h"

#include "../fw/hardware_config.h"
#include "travel_sensor.h"
#include <stdint.h>

#define ADC_MAX             4095
#define CALIBRATION_SAMPLES 64
// Smallest movement that counts as reversed wiring, about 1% of the sensor range. Well above averaged ADC noise.
#define REVERSED_MIN_COUNTS 40

static uint16_t linear_sensor_read_average(struct travel_sensor *sensor) {
    uint32_t sum = 0;

    adc_select_input(sensor->comm.adc.adc_num);
    for (int i = 0; i < CALIBRATION_SAMPLES; i++) { sum += adc_read(); }
    return (uint16_t)((sum + CALIBRATION_SAMPLES / 2) / CALIBRATION_SAMPLES);
}

static void linear_sensor_init(struct travel_sensor *sensor) { adc_gpio_init(sensor->comm.adc.gpio); }

static bool linear_sensor_check_availability(struct travel_sensor *sensor) {
    sensor->available = true;
    return true; // XXX: AFAIK there is no way to check this for the ADC.
}

static bool linear_sensor_start(struct travel_sensor *sensor, uint16_t baseline, bool inverted) {
    sensor->baseline = baseline;
    sensor->inverted = inverted;
    sensor->available = true;
    sensor->last_value = 0xffff;
    sensor->read_errors = 0;
    return true;
}

static uint16_t linear_sensor_measure(struct travel_sensor *sensor) {
    adc_select_input(sensor->comm.adc.adc_num);
    int32_t travel = (int32_t)adc_read() - sensor->baseline;
    if (sensor->inverted) {
        travel = -travel;
    }

    // Noise at full extension can read slightly below the baseline. That must not wrap around to 65535.
    if (travel < 0) {
        return 0;
    }
    return travel > ADC_MAX ? ADC_MAX : (uint16_t)travel;
}

static void linear_sensor_calibrate_expanded(struct travel_sensor *sensor) {
    sensor->baseline = linear_sensor_read_average(sensor);
}

static void linear_sensor_calibrate_compressed(struct travel_sensor *sensor) {
    sensor->inverted = linear_sensor_read_average(sensor) + REVERSED_MIN_COUNTS <= sensor->baseline;
}

#ifdef FORK_LINEAR
struct travel_sensor fork_sensor = {
    .comm.adc = {FORK_ADC, FORK_PIN_ADC},
    .init = linear_sensor_init,
    .check_availability = linear_sensor_check_availability,
    .start = linear_sensor_start,
    .calibrate_expanded = linear_sensor_calibrate_expanded,
    .calibrate_compressed = linear_sensor_calibrate_compressed,
    .measure = linear_sensor_measure,
};
#endif

#ifdef SHOCK_LINEAR
struct travel_sensor shock_sensor = {
    .comm.adc = {SHOCK_ADC, SHOCK_PIN_ADC},
    .init = linear_sensor_init,
    .check_availability = linear_sensor_check_availability,
    .start = linear_sensor_start,
    .calibrate_expanded = linear_sensor_calibrate_expanded,
    .calibrate_compressed = linear_sensor_calibrate_compressed,
    .measure = linear_sensor_measure,
};
#endif
