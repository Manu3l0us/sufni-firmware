#pragma once
#include "pico/types.h"

#define GPIO_FUNC_SPI 1
#define GPIO_FUNC_UART 2
#define GPIO_FUNC_I2C 3
#define GPIO_OUT      true
void gpio_init(uint gpio);
void gpio_set_function(uint gpio, int function);
void gpio_pull_up(uint gpio);
void gpio_set_dir(uint gpio, bool out);
void gpio_put(uint gpio, bool value);
bool gpio_get(uint gpio);
