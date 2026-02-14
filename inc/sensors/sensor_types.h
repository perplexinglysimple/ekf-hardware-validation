#ifndef HW_SENSOR_TYPES_H
#define HW_SENSOR_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef enum sensor_id_e
{
    SENSOR_ID_TMP102 = 0,
    SENSOR_ID_BMP384 = 1,
    SENSOR_ID_ICM20948 = 2,
    SENSOR_ID_SAM_M8Q = 3
} sensor_id_t;

typedef struct tmp102_sample_s
{
    float temperature_c;
} tmp102_sample_t;

typedef struct bmp384_sample_s
{
    float temperature_c;
    float pressure_pa;
} bmp384_sample_t;

typedef struct icm20948_sample_s
{
    float accel_mps2[3];
    float gyro_dps[3];
    float temperature_c;
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temperature_raw;
    int16_t mag_raw[3];
    bool mag_valid;
} icm20948_sample_t;

typedef struct sam_m8q_sample_s
{
    bool valid_fix;
    uint8_t fix_type;
    uint8_t satellites;
    float latitude_deg;
    float longitude_deg;
    float altitude_m;
    float speed_mps;
    float course_deg;
    float hdop;
} sam_m8q_sample_t;

typedef struct sensor_sample_s
{
    uint32_t tick_ms;
    sensor_id_t id;
    union
    {
        tmp102_sample_t tmp102;
        bmp384_sample_t bmp384;
        icm20948_sample_t icm20948;
        sam_m8q_sample_t sam_m8q;
    } data;
} sensor_sample_t;

#endif
