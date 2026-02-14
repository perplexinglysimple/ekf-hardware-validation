#ifndef HW_BMP384_SENSOR_H
#define HW_BMP384_SENSOR_H

#include <stdbool.h>

bool bmp384_sensor_init(unsigned char i2c_address);
bool bmp384_sensor_read(float* temperature_c, float* pressure_pa);

#endif
