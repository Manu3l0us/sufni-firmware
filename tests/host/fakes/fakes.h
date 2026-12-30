#pragma once
// Controls for the fake hardware. fakes_reset() runs before every test.
#include "pico/types.h"
#include <stddef.h>

void fakes_reset(void);

// ADC input values, 0-4095.
extern uint16_t fake_adc[5];
extern int fake_adc_noise; // reads alternate between value + noise and value - noise

// AS5600 on each I2C bus. angle is the raw shaft angle, 0-4095.
struct fake_as5600 {
    bool connected;
    bool stuck;        // the bus hangs until it is recovered
    int stuck_after;   // gets stuck at this transfer from now on, counted from 1; 0 = never
    bool stays_stuck;  // recovering the bus doesn't help
    int lost_after;    // unplugged at this transfer, without power; 0 = never
    int recoveries;
    bool magnet;
    uint16_t angle;
    uint8_t regs[256];
    uint8_t pointer;
};
extern struct fake_as5600 fake_as5600[2];

// LSM6DSO at address 0x6B on I2C0. Readings are scaled by the range the driver selects and stop at full scale.
struct fake_lsm6dso {
    uint8_t id; // LSM6DSO by default
    bool connected;
    float accel_g[3];
    uint8_t regs[256];
    uint8_t pointer;
};
extern struct fake_lsm6dso fake_lsm6dso;
extern unsigned int fake_i2c_baudrate[2];

// The left button is pressed as soon as the code waits for it. The hook runs at each press (1, 2, ...).
extern void (*fake_on_press)(int press);
// Answer the next question on the display with the right button instead of the left one.
extern bool fake_press_right;
// Nobody touches the buttons.
extern bool fake_buttons_idle;

int fake_file_synced_size(const char *path); // what would be left after a power failure

// Repeating timers. Each call runs every active timer once.
void fake_run_timers(void);
int fake_active_timers(void);

// Was this message shown on the display since the last reset?
bool fake_display_showed(const char *message);

// SD card
void fake_file_put(const char *path, const void *data, size_t len);
int fake_file_size(const char *path); // -1 if the file doesn't exist
const uint8_t *fake_file_data(const char *path);
void fake_file_truncate(const char *path, size_t len);
extern volatile bool fake_card_present; // a removed card must also be restarted by the driver once it is back
extern volatile bool fake_card_blocked; // writes take forever until this is cleared
extern volatile int fake_idle_loops; // counts calls of tight_loop_contents
extern int fake_file_reads;      // number of f_read calls
extern int fake_disk_space_left; // bytes that can still be written; -1 = unlimited
