#pragma once
#include "pico/types.h"
#include <stddef.h>

// Only enough to compile drivers that also support SPI. No SPI device is simulated.
typedef struct spi_inst spi_inst_t;
#define SPI_CPOL_1    1
#define SPI_CPHA_1    1
#define SPI_MSB_FIRST 1
uint spi_init(spi_inst_t *spi, uint baudrate);
void spi_set_format(spi_inst_t *spi, uint data_bits, int cpol, int cpha, int order);
int spi_write_blocking(spi_inst_t *spi, const uint8_t *src, size_t len);
int spi_read_blocking(spi_inst_t *spi, uint8_t repeated_tx_data, uint8_t *dst, size_t len);
