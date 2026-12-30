#include "clock_save.h"

#include "../util/log.h"
#include "hardware/sync.h"
#include <stdbool.h>

#define CLOCK_SAVE_ATTEMPTS 3

static volatile bool save_requested;

void clock_save_request(void) {
    __dmb(); // the new time must be visible to core 0 before the request
    save_requested = true;
}

static bool save_time(struct ds3231 *rtc, time_t time) {
    struct tm want;
    struct tm next; // the clock may already have moved on by one second
    struct tm got;
    time_t time_next = time + 1;

    if (gmtime_r(&time, &want) == NULL || gmtime_r(&time_next, &next) == NULL || !ds3231_set_datetime(rtc, &want) ||
        !ds3231_get_datetime(rtc, &got)) {
        return false;
    }
    const struct tm *expected = got.tm_sec == want.tm_sec ? &want : &next;
    return got.tm_sec == expected->tm_sec && got.tm_min == expected->tm_min && got.tm_hour == expected->tm_hour &&
           got.tm_mday == expected->tm_mday && got.tm_mon == expected->tm_mon && got.tm_year == expected->tm_year;
}

void clock_save_service(struct ds3231 *rtc, time_t (*now)(void)) {
    if (!save_requested) {
        return;
    }
    // Clear it first, so that a request during the write leads to another one.
    save_requested = false;
    __dmb();

    for (int attempt = 0; attempt < CLOCK_SAVE_ATTEMPTS; attempt++) {
        if (save_time(rtc, now()) && ds3231_clear_stopped(rtc)) {
            return;
        }
    }
    LOG("DS3231", "Could not save the time\n");
}
