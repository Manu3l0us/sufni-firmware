#include "test.h"

#include "../../src/fw/hardware_config.h"
#include "../../src/sensor/travel/travel_sensor.h"

static struct fake_as5600 *const encoder = &fake_as5600[0];

static void linear_measures_from_baseline(void) {
    fake_adc[SHOCK_ADC] = 500;
    shock_sensor.calibrate_expanded(&shock_sensor);
    CHECK_INT(shock_sensor.baseline, 500);
    CHECK_INT(shock_sensor.measure(&shock_sensor), 0);
    fake_adc[SHOCK_ADC] = 1500;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 1000);
    fake_adc[SHOCK_ADC] = 4095;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 3595);
}

static void linear_below_baseline_reads_zero(void) {
    shock_sensor.start(&shock_sensor, 500, false);
    fake_adc[SHOCK_ADC] = 499;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 0);
    fake_adc[SHOCK_ADC] = 0;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 0);
}

static void linear_supports_reversed_wiring(void) {
    fake_adc[SHOCK_ADC] = 3000;
    shock_sensor.calibrate_expanded(&shock_sensor);
    fake_adc[SHOCK_ADC] = 1000;
    shock_sensor.calibrate_compressed(&shock_sensor);
    fake_adc[SHOCK_ADC] = 2000;
    CHECK_INT(shock_sensor.measure(&shock_sensor), 1000);
    fake_adc[SHOCK_ADC] = 3001; // just past full extension
    CHECK_INT(shock_sensor.measure(&shock_sensor), 0);
}

static void linear_direction_is_relearned(void) {
    shock_sensor.start(&shock_sensor, 3000, true); // from an older calibration
    fake_adc[SHOCK_ADC] = 500;
    shock_sensor.calibrate_expanded(&shock_sensor);
    fake_adc[SHOCK_ADC] = 560; // the manual asks for only a slight compression
    shock_sensor.calibrate_compressed(&shock_sensor);
    CHECK(!shock_sensor.inverted);
    fake_adc[SHOCK_ADC] = 440;
    shock_sensor.calibrate_compressed(&shock_sensor);
    CHECK(shock_sensor.inverted);
}

static void linear_noise_does_not_reverse_direction(void) {
    fake_adc[SHOCK_ADC] = 500;
    fake_adc_noise = 15;
    shock_sensor.calibrate_expanded(&shock_sensor);
    fake_adc[SHOCK_ADC] = 495; // barely moved
    shock_sensor.calibrate_compressed(&shock_sensor);
    CHECK(!shock_sensor.inverted);
}

static void linear_baseline_is_averaged(void) {
    fake_adc[SHOCK_ADC] = 500;
    fake_adc_noise = 8;
    shock_sensor.calibrate_expanded(&shock_sensor);
    CHECK_INT(shock_sensor.baseline, 500);
}

static void rotational_measures_from_baseline(void) {
    encoder->angle = 1000;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    CHECK_INT(fork_sensor.measure(&fork_sensor), 0);
    encoder->angle = 1500;
    CHECK_INT(fork_sensor.measure(&fork_sensor), 500);
}

static void rotational_handles_wrap_around(void) {
    CHECK(fork_sensor.start(&fork_sensor, 4000, false));
    encoder->angle = 100;
    CHECK_INT(fork_sensor.measure(&fork_sensor), 196);
}

static void rotational_detects_direction(void) {
    encoder->angle = 2000;
    fork_sensor.calibrate_expanded(&fork_sensor);
    encoder->angle = 1400;
    fork_sensor.calibrate_compressed(&fork_sensor);
    CHECK_INT(fork_sensor.baseline, 2000);
    CHECK(fork_sensor.inverted);
    encoder->angle = 1700;
    CHECK_INT(fork_sensor.measure(&fork_sensor), 300);

    encoder->angle = 2000;
    fork_sensor.calibrate_expanded(&fork_sensor);
    encoder->angle = 2600;
    fork_sensor.calibrate_compressed(&fork_sensor);
    CHECK(!fork_sensor.inverted);
    encoder->angle = 2300;
    CHECK_INT(fork_sensor.measure(&fork_sensor), 300);
}

static void rotational_inverted_zero_stays_in_range(void) {
    encoder->angle = 1000;
    CHECK(fork_sensor.start(&fork_sensor, 1000, true));
    CHECK_INT(fork_sensor.measure(&fork_sensor), 0);
}

static void rotational_needs_encoder_and_magnet(void) {
    CHECK(fork_sensor.check_availability(&fork_sensor));
    encoder->magnet = false;
    CHECK(!fork_sensor.check_availability(&fork_sensor));
    CHECK_INT(fork_sensor.measure(&fork_sensor), 0xffff);
    encoder->magnet = true;
    encoder->connected = false;
    CHECK(!fork_sensor.check_availability(&fork_sensor));
    CHECK(!fork_sensor.start(&fork_sensor, 1000, false));
}

static void rotational_reports_failed_read(void) {
    encoder->angle = 1500;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    encoder->connected = false; // cable comes loose while recording
    CHECK_INT(fork_sensor.measure(&fork_sensor), 0xffff);
}

static void failed_reads_repeat_last_value(void) {
    encoder->angle = 1500;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    encoder->connected = false;
    for (int i = 0; i < 10; i++) { CHECK_INT(travel_sensor_sample(&fork_sensor), 500); }
    CHECK_INT(fork_sensor.read_errors, 10);

    CHECK(!fork_sensor.start(&fork_sensor, 1000, false)); // next recording, still unplugged
    CHECK_INT(travel_sensor_sample(&fork_sensor), 0xffff);
}

static void reconnected_encoder_gets_its_zero_back(void) {
    encoder->angle = 1500;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    encoder->connected = false;
    travel_sensor_sample(&fork_sensor);
    encoder->connected = true;
    encoder->regs[1] = encoder->regs[2] = 0; // it lost power
    encoder->angle = 1600;
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    CHECK_INT(travel_sensor_sample(&fork_sensor), 600);
    CHECK_INT(fork_sensor.read_errors, 3);
}

static void stuck_bus_does_not_freeze_the_device(void) {
    encoder->angle = 1500;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    encoder->stuck = true;
    CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    CHECK_INT(encoder->recoveries, 1);
    encoder->stuck = true;
    CHECK(!fork_sensor.check_availability(&fork_sensor));
    CHECK_INT(encoder->recoveries, 2);
    CHECK(fork_sensor.check_availability(&fork_sensor));
}

// Zero position 1000, PWM output, 2 LSB hysteresis, 4x slow filter, 6 LSB fast filter threshold
static void check_encoder_settings(void) {
    CHECK_INT(encoder->regs[1] << 8 | encoder->regs[2], 1000);
    CHECK_INT(encoder->regs[7], 0x06);
    CHECK_INT(encoder->regs[8], 0x28);
}

static void start_sets_up_the_encoder(void) {
    encoder->regs[7] = 0x20; // watchdog and PWM frequency are left alone
    encoder->regs[8] = 0xc0;
    CHECK(fork_sensor.start(&fork_sensor, 1000, false));
    CHECK_INT(encoder->regs[7], 0x26);
    CHECK_INT(encoder->regs[8], 0xe8);
}

static void start_survives_a_bus_that_gets_stuck_at_any_point(void) {
    for (int transfer = 1; transfer <= 30; transfer++) {
        fakes_reset();
        encoder->angle = 1500;
        encoder->stuck_after = transfer;
        CHECK(fork_sensor.start(&fork_sensor, 1000, false));
        encoder->stuck_after = 0;
        check_encoder_settings();
        CHECK_INT(travel_sensor_sample(&fork_sensor), 500);
    }
}

static void start_reports_an_encoder_lost_at_any_point(void) {
    int transfer = 1;
    for (; transfer <= 30; transfer++) {
        fakes_reset();
        encoder->lost_after = transfer;
        bool started = fork_sensor.start(&fork_sensor, 1000, false);
        if (encoder->connected) {
            break; // start needs fewer transfers than this
        }
        CHECK(!started);
        CHECK(!fork_sensor.available);
    }
    CHECK(transfer > 5 && transfer <= 30);
}

static void start_gives_up_on_a_bus_that_stays_stuck(void) {
    encoder->stuck = encoder->stays_stuck = true;
    CHECK(!fork_sensor.start(&fork_sensor, 1000, false));
    CHECK(!fork_sensor.available);
}

static void calibration_never_uses_a_failed_read(void) {
    for (int transfer = 1; transfer <= 30; transfer++) {
        for (int stuck = 0; stuck <= 1; stuck++) {
            fakes_reset();
            encoder->angle = 1000;
            *(stuck ? &encoder->stuck_after : &encoder->lost_after) = transfer;
            fork_sensor.calibrate_expanded(&fork_sensor);
            CHECK(fork_sensor.baseline == 1000 || fork_sensor.baseline == 0xffff);
            if (fork_sensor.baseline == 0xffff) {
                continue;
            }
            encoder->angle = 1300;
            fork_sensor.calibrate_compressed(&fork_sensor);
            CHECK(fork_sensor.baseline == 1000 || fork_sensor.baseline == 0xffff);
            CHECK(!fork_sensor.inverted);
        }
    }
}

void travel_tests(void) {
    RUN(linear_measures_from_baseline);
    RUN(linear_below_baseline_reads_zero);
    RUN(linear_supports_reversed_wiring);
    RUN(linear_direction_is_relearned);
    RUN(linear_noise_does_not_reverse_direction);
    RUN(linear_baseline_is_averaged);
    RUN(rotational_measures_from_baseline);
    RUN(rotational_handles_wrap_around);
    RUN(rotational_detects_direction);
    RUN(rotational_inverted_zero_stays_in_range);
    RUN(rotational_needs_encoder_and_magnet);
    RUN(rotational_reports_failed_read);
    RUN(failed_reads_repeat_last_value);
    RUN(reconnected_encoder_gets_its_zero_back);
    RUN(stuck_bus_does_not_freeze_the_device);
    RUN(start_sets_up_the_encoder);
    RUN(start_survives_a_bus_that_gets_stuck_at_any_point);
    RUN(start_reports_an_encoder_lost_at_any_point);
    RUN(start_gives_up_on_a_bus_that_stays_stuck);
    RUN(calibration_never_uses_a_failed_read);
}
