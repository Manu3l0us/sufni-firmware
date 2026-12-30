#pragma once
#include "pico/types.h"

void multicore_fifo_push_blocking(uint32_t data);
uint32_t multicore_fifo_pop_blocking(void);
bool multicore_fifo_rvalid(void);
