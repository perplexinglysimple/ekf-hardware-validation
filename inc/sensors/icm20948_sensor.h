#ifndef HW_ICM20948_SENSOR_H
#define HW_ICM20948_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

bool icm20948_sensor_init(unsigned char i2c_address);
const char* icm20948_sensor_last_init_error(void);
bool icm20948_sensor_read(float accel_mps2[3],
                          float gyro_dps[3],
                          float* temperature_c,
                          int16_t accel_raw[3],
                          int16_t gyro_raw[3],
                          int16_t* temperature_raw,
                          int16_t mag_raw[3],
                          bool* mag_valid);

#endif
