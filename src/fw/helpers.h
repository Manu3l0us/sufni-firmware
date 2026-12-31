#ifndef HELPERS_H
#define HELPERS_H

#include <stdbool.h>
#include <stdint.h>

#include "hardware_config.h"

void soft_reset(void);

// Starts the Wi-Fi chip and checks that it answers. It also tells whether USB power is connected.
bool wifi_chip_start(uint32_t country);
void wifi_chip_stop(void);
bool wifi_chip_works(void);

// Without a working Wi-Fi chip, this can't be measured and is assumed to be true.
bool on_battery(void);
float read_voltage(void);

// Looks for a computer on USB for up to a second. A computer that gets no answers can have trouble with its other USB
// devices too, so the device only shows up on USB while this function runs or after it has returned true. Then
// tud_task() has to be called all the time. give_up (may be NULL) can end the search early.
bool msc_present(bool (*give_up)(void));
void usb_disconnect(void);

// 0-100, also when the voltage is outside the expected range
static inline uint8_t battery_percentage(float voltage) {
    float percentage = (voltage - BATTERY_MIN_V) / BATTERY_RANGE * 100;
    return percentage <= 0 ? 0 : percentage >= 100 ? 100 : (uint8_t)percentage;
}

#endif // HELPERS_H