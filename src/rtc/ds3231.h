#ifndef _DS3231_H
#define _DS3231_H

#include <stdbool.h>
#include <time.h>
#include "../pio_i2c/pio_i2c.h"

#ifdef __cplusplus
extern "C" {
#endif

struct ds3231 {
    PIO pio;
    uint sm;
    int (*i2c_write)(PIO, uint, uint8_t, const uint8_t *, uint);
    int (*i2c_read)(PIO, uint, uint8_t, uint8_t *, uint);
};

void ds3231_init(struct ds3231 *d, PIO pio, uint sm, int (*i2c_write)(PIO, uint, uint8_t, const uint8_t *, uint),
                 int (*i2c_read)(PIO, uint, uint8_t, uint8_t *, uint));

bool ds3231_get_datetime(struct ds3231 *d, struct tm *tm);

bool ds3231_set_datetime(struct ds3231 *d, const struct tm *tm);

// The clock remembers if it has stopped, usually because of an empty or missing battery. Its time can't be trusted then.
// Returns false if the clock doesn't answer.
bool ds3231_has_stopped(struct ds3231 *d);

// Call after setting the time.
bool ds3231_clear_stopped(struct ds3231 *d);

#endif // _DS3231_H
