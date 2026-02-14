#ifndef HW_PLATFORM_SPI_H
#define HW_PLATFORM_SPI_H

#include <stdbool.h>
#include <stdint.h>

bool platform_spi0_init(uint32_t bit_rate_hz);
bool platform_spi0_set_bitrate(uint32_t bit_rate_hz);
void platform_spi0_cs_assert(void);
void platform_spi0_cs_deassert(void);
uint8_t platform_spi0_transfer(uint8_t tx_byte);

#endif
