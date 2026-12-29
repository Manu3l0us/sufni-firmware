#pragma once
#include "pico/types.h"

#define GPIO_FUNC_I2C 3
void gpio_init(uint gpio);
void gpio_set_function(uint gpio, int function);
void gpio_pull_up(uint gpio);
bool gpio_get(uint gpio);
