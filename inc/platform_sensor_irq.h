#ifndef HW_PLATFORM_SENSOR_IRQ_H
#define HW_PLATFORM_SENSOR_IRQ_H

#include <stdbool.h>
#include <stdint.h>

typedef enum sensor_irq_source_e
{
    SENSOR_IRQ_BMP384 = 0,
    SENSOR_IRQ_ICM20948 = 1
} sensor_irq_source_t;

bool platform_sensor_irq_init(void);
bool platform_sensor_wait(sensor_irq_source_t source, uint32_t timeout_ms);

#endif
