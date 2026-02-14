#ifndef HW_TMP102_SENSOR_H
#define HW_TMP102_SENSOR_H

#include <stdbool.h>

bool tmp102_sensor_init(unsigned char i2c_address);
bool tmp102_sensor_read(float* temperature_c);

#endif
