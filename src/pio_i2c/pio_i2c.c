/**
 * Copyright (c) 2021 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "pio_i2c.h"

#include "hardware/gpio.h"
#include "pico/time.h"

// Longest time without progress. Interrupts that wait for a broken sensor can take a few ms.
#define TIMEOUT_US 20000u
#define HALF_BIT_US 5u

const int PIO_I2C_ICOUNT_LSB = 10;
const int PIO_I2C_FINAL_LSB = 9;
const int PIO_I2C_DATA_LSB = 1;
const int PIO_I2C_NAK_LSB = 0;

bool pio_i2c_check_error(PIO pio, uint sm) { return pio_interrupt_get(pio, sm); }

// A device or a short circuit can hold the clock low forever. A timeout sets the same flag as a missing answer (NAK),
// so that the rest of the transfer is skipped.
static bool failed_or_timed_out(PIO pio, uint sm, uint32_t waiting_since) {
    if (!pio_i2c_check_error(pio, sm) && time_us_32() - waiting_since > TIMEOUT_US) {
        pio->irq_force = 1u << sm;
    }
    return pio_i2c_check_error(pio, sm);
}

static uint sda_pin(PIO pio, uint sm) {
    return (pio->sm[sm].pinctrl & PIO_SM0_PINCTRL_SET_BASE_BITS) >> PIO_SM0_PINCTRL_SET_BASE_LSB;
}
static uint scl_pin(PIO pio, uint sm) { return sda_pin(pio, sm) + 1; }

static bool bus_is_free(PIO pio, uint sm) { return gpio_get(sda_pin(pio, sm)) && gpio_get(scl_pin(pio, sm)); }

// The pin direction is inverted, see i2c.pio: true releases the line, false pulls it low.
static void set_line(PIO pio, uint sm, uint pin, bool released) {
    pio_sm_set_consecutive_pindirs(pio, sm, pin, 1, released);
    busy_wait_us(HALF_BIT_US);
}

// Restarts the state machine and ends the transfer on the bus, whatever state they are in.
static void pio_i2c_recover(PIO pio, uint sm) {
    const uint sda = sda_pin(pio, sm);
    const uint scl = scl_pin(pio, sm);

    pio_sm_set_enabled(pio, sm, false);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_restart(pio, sm);

    // A device that was interrupted while sending needs up to 9 clock pulses to let go of the data line.
    set_line(pio, sm, scl, false);
    set_line(pio, sm, sda, true);
    set_line(pio, sm, scl, true);
    for (int i = 0; i < 9 && !gpio_get(sda); i++) {
        set_line(pio, sm, scl, false);
        set_line(pio, sm, scl, true);
    }
    // Stop condition
    set_line(pio, sm, scl, false);
    set_line(pio, sm, sda, false);
    set_line(pio, sm, scl, true);
    set_line(pio, sm, sda, true);

    pio_sm_exec(pio, sm,
                (pio->sm[sm].execctrl & PIO_SM0_EXECCTRL_WRAP_BOTTOM_BITS) >> PIO_SM0_EXECCTRL_WRAP_BOTTOM_LSB);
    pio_interrupt_clear(pio, sm);
    pio_sm_set_enabled(pio, sm, true);
}

void pio_i2c_rx_enable(PIO pio, uint sm, bool en) {
    if (en)
        hw_set_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
    else
        hw_clear_bits(&pio->sm[sm].shiftctrl, PIO_SM0_SHIFTCTRL_AUTOPUSH_BITS);
}

// If I2C is ok, block and push data. Otherwise fall straight through.
void pio_i2c_put_or_err(PIO pio, uint sm, uint16_t data) {
    uint32_t start = time_us_32();
    while (pio_sm_is_tx_fifo_full(pio, sm))
        if (failed_or_timed_out(pio, sm, start))
            return;
    if (pio_i2c_check_error(pio, sm))
        return;
    // some versions of GCC dislike this
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wstrict-aliasing"
    *(io_rw_16 *)&pio->txf[sm] = data;
#pragma GCC diagnostic pop
}

uint8_t pio_i2c_get(PIO pio, uint sm) { return (uint8_t)pio_sm_get(pio, sm); }

void pio_i2c_start(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 1u << PIO_I2C_ICOUNT_LSB); // Escape code for 2 instruction sequence
    pio_i2c_put_or_err(
        pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0]); // We are already in idle state, just pull SDA low
    pio_i2c_put_or_err(pio, sm,
                       set_scl_sda_program_instructions[I2C_SC0_SD0]); // Also pull clock low so we can present data
}

void pio_i2c_stop(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 2u << PIO_I2C_ICOUNT_LSB);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0]); // SDA is unknown; pull it down
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0]); // Release clock
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD1]); // Release SDA to return to idle state
};

void pio_i2c_repstart(PIO pio, uint sm) {
    pio_i2c_put_or_err(pio, sm, 3u << PIO_I2C_ICOUNT_LSB);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD1]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD1]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC1_SD0]);
    pio_i2c_put_or_err(pio, sm, set_scl_sda_program_instructions[I2C_SC0_SD0]);
}

static void pio_i2c_wait_idle(PIO pio, uint sm) {
    // Finished when TX runs dry or SM hits an IRQ
    uint32_t start = time_us_32();
    pio->fdebug = 1u << (PIO_FDEBUG_TXSTALL_LSB + sm);
    while (!(pio->fdebug & 1u << (PIO_FDEBUG_TXSTALL_LSB + sm) || failed_or_timed_out(pio, sm, start)))
        tight_loop_contents();
}

// If a line is stuck, no transfer can work. This also notices a stuck data line, which looks like an answer.
static bool prepare_bus(PIO pio, uint sm) {
    if (!bus_is_free(pio, sm)) {
        pio_i2c_recover(pio, sm);
    }
    return bus_is_free(pio, sm);
}

static int finish_transfer(PIO pio, uint sm) {
    pio_i2c_stop(pio, sm);
    pio_i2c_wait_idle(pio, sm);
    if (pio_i2c_check_error(pio, sm)) {
        pio_i2c_recover(pio, sm);
        return -1;
    }
    return 0;
}

int pio_i2c_write_blocking(PIO pio, uint sm, uint8_t addr, const uint8_t *txbuf, uint len) {
    if (!prepare_bus(pio, sm)) {
        return -1;
    }
    pio_i2c_start(pio, sm);
    pio_i2c_rx_enable(pio, sm, false);
    pio_i2c_put_or_err(pio, sm, (addr << 2) | 1u);
    while (len && !pio_i2c_check_error(pio, sm)) {
        --len;
        pio_i2c_put_or_err(pio, sm, (*txbuf++ << PIO_I2C_DATA_LSB) | ((len == 0) << PIO_I2C_FINAL_LSB) | 1u);
    }
    return finish_transfer(pio, sm);
}

int pio_i2c_read_blocking(PIO pio, uint sm, uint8_t addr, uint8_t *rxbuf, uint len) {
    if (!prepare_bus(pio, sm)) {
        return -1;
    }
    pio_i2c_start(pio, sm);
    pio_i2c_rx_enable(pio, sm, true);
    while (!pio_sm_is_rx_fifo_empty(pio, sm)) (void)pio_i2c_get(pio, sm);
    pio_i2c_put_or_err(pio, sm, (addr << 2) | 3u);
    uint32_t tx_remain = len; // Need to stuff 0xff bytes in to get clocks

    bool first = true;
    uint32_t last_progress = time_us_32();

    while ((tx_remain || len) && !failed_or_timed_out(pio, sm, last_progress)) {
        if (tx_remain && !pio_sm_is_tx_fifo_full(pio, sm)) {
            --tx_remain;
            pio_i2c_put_or_err(pio, sm,
                               (0xffu << 1) | (tx_remain ? 0 : (1u << PIO_I2C_FINAL_LSB) | (1u << PIO_I2C_NAK_LSB)));
        }
        if (!pio_sm_is_rx_fifo_empty(pio, sm)) {
            last_progress = time_us_32();
            if (first) {
                // Ignore returned address byte
                (void)pio_i2c_get(pio, sm);
                first = false;
            } else {
                --len;
                *rxbuf++ = pio_i2c_get(pio, sm);
            }
        }
    }
    return finish_transfer(pio, sm);
}
