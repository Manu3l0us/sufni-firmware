#pragma once
#include "pico/types.h"
#include <stddef.h>
#include <stdint.h>

typedef struct fake_uart uart_inst_t;
#define uart0 ((uart_inst_t *)0)
#define UART0_IRQ 20

uint uart_init(uart_inst_t *uart, uint baudrate);
void uart_set_fifo_enabled(uart_inst_t *uart, bool enabled);
void uart_set_irq_enables(uart_inst_t *uart, bool rx, bool tx);
void uart_write_blocking(uart_inst_t *uart, const uint8_t *src, size_t len);
bool uart_is_readable(uart_inst_t *uart);
char uart_getc(uart_inst_t *uart);
