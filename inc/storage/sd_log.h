#ifndef HW_STORAGE_SD_LOG_H
#define HW_STORAGE_SD_LOG_H

#include <stdbool.h>
#include <stdint.h>

typedef enum sd_log_stream_e
{
    SD_LOG_STREAM_SYSTEM = 0,
    SD_LOG_STREAM_TMP102 = 1,
    SD_LOG_STREAM_BMP384 = 2,
    SD_LOG_STREAM_ICM20948 = 3,
    SD_LOG_STREAM_SAM_M8Q = 4,
    SD_LOG_STREAM_EKF = 5,
    SD_LOG_STREAM_COUNT
} sd_log_stream_t;

bool sd_log_init(void);
bool sd_log_write_line(const char* text);
bool sd_log_write_stream(sd_log_stream_t stream, const char* text);
bool sd_log_flush(void);
bool sd_log_is_ready(void);
const char* sd_log_last_error(void);
uint32_t sd_log_last_code(void);

#endif
