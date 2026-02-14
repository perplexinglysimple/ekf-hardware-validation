#ifndef HW_PLATFORM_I2C_H
#define HW_PLATFORM_I2C_H

#include <stdbool.h>
#include <stdint.h>

bool platform_i2c0_init(void);
bool platform_i2c0_write(uint8_t address_7bit, const uint8_t* data, uint32_t len);
bool platform_i2c0_read(uint8_t address_7bit, uint8_t* data, uint32_t len);
bool platform_i2c0_write_read(uint8_t address_7bit,
                              const uint8_t* tx_data,
                              uint32_t tx_len,
                              uint8_t* rx_data,
                              uint32_t rx_len);
bool platform_i2c0_write_reg(uint8_t address_7bit, uint8_t reg, const uint8_t* data, uint32_t len);
bool platform_i2c0_read_reg(uint8_t address_7bit, uint8_t reg, uint8_t* data, uint32_t len);

#endif
