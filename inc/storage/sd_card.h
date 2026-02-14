#ifndef HW_STORAGE_SD_CARD_H
#define HW_STORAGE_SD_CARD_H

#include <stdbool.h>
#include <stdint.h>

bool sd_card_init(void);
bool sd_card_read_block(uint32_t lba, uint8_t data[512]);
bool sd_card_write_block(uint32_t lba, const uint8_t data[512]);
bool sd_card_is_initialized(void);
const char* sd_card_last_error(void);
uint32_t sd_card_last_code(void);

#endif
