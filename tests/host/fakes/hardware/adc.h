#pragma once
#include "pico/types.h"

void adc_gpio_init(uint gpio);
void adc_select_input(uint input);
uint16_t adc_read(void);
