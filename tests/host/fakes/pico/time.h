#pragma once
#include "pico/types.h"

// Time only moves when the code under test sleeps or waits, so tests run instantly.
absolute_time_t get_absolute_time(void);
absolute_time_t make_timeout_time_ms(uint32_t ms);
int64_t absolute_time_diff_us(absolute_time_t from, absolute_time_t to);
void sleep_ms(uint32_t ms);
void tight_loop_contents(void);
