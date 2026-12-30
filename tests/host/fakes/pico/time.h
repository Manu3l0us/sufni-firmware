#pragma once
#include "pico/error.h"
#include "pico/types.h"

// Time only moves when the code under test sleeps or waits, so tests run instantly.
absolute_time_t get_absolute_time(void);
absolute_time_t make_timeout_time_ms(uint32_t ms);
int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to);
void sleep_ms(uint32_t ms);
uint64_t time_us_64(void);
static inline uint32_t time_us_32(void) { return (uint32_t)time_us_64(); }
static inline bool time_reached(absolute_time_t t) { return time_us_64() >= t; }

typedef struct repeating_timer repeating_timer_t;
typedef bool (*repeating_timer_callback_t)(repeating_timer_t *timer);
struct repeating_timer {
    repeating_timer_callback_t callback;
    void *user_data;
};
bool add_repeating_timer_us(int64_t delay_us, repeating_timer_callback_t callback, void *user_data,
                            repeating_timer_t *timer);
bool cancel_repeating_timer(repeating_timer_t *timer);
void tight_loop_contents(void);
