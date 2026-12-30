#ifndef _CLOCK_SAVE_H
#define _CLOCK_SAVE_H

#include "ds3231.h"
#include <time.h>

// The DS3231 shares its bus with the display. The bus has no lock, so only the main loop on core 0 may use it.
// Code on core 1 or in an interrupt requests a save here instead.

// Can be called from any core and from interrupts.
void clock_save_request(void);

// Writes the current time to the DS3231 if it was requested. Call regularly on core 0, between display updates.
void clock_save_service(struct ds3231 *rtc, time_t (*now)(void));

#endif // _CLOCK_SAVE_H
