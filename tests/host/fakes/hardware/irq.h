#pragma once
#include "pico/types.h"

void irq_set_exclusive_handler(uint num, void (*handler)(void));
void irq_set_enabled(uint num, bool enabled);
