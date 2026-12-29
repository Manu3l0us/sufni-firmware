#pragma once
#include "pico/types.h"
#include <stddef.h>

typedef struct i2c_inst {
    int index;
} i2c_inst_t;
extern i2c_inst_t fake_i2c[2];
#define i2c0 (&fake_i2c[0])
#define i2c1 (&fake_i2c[1])

uint i2c_init(i2c_inst_t *i2c, uint baudrate);
uint i2c_set_baudrate(i2c_inst_t *i2c, uint baudrate);
int i2c_write_blocking(i2c_inst_t *i2c, uint8_t addr, const uint8_t *src, size_t len, bool nostop);
int i2c_read_blocking(i2c_inst_t *i2c, uint8_t addr, uint8_t *dst, size_t len, bool nostop);
