#ifndef HW_PLATFORM_UART_H
#define HW_PLATFORM_UART_H

#include <stdbool.h>
#include <stdint.h>

bool platform_uart1_init(uint32_t baudrate);
bool platform_uart1_read_byte(uint8_t* out_byte);
void platform_uart1_write(const uint8_t* data, uint32_t len);

#endif
