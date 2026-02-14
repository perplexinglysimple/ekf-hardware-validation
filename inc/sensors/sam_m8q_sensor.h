#ifndef HW_SAM_M8Q_SENSOR_H
#define HW_SAM_M8Q_SENSOR_H

#include <stdbool.h>

#include "sensors/sensor_types.h"

bool sam_m8q_sensor_init(unsigned int baudrate);
bool sam_m8q_sensor_poll(sam_m8q_sample_t* sample, bool* updated);

#endif
