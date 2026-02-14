#ifndef HW_PLATFORM_SERVO_H
#define HW_PLATFORM_SERVO_H

#include <stdbool.h>
#include <stdint.h>

bool platform_servo_rudder_init(void);
bool platform_servo_rudder_set_pulse_us(uint16_t pulse_us);

#endif
