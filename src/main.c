#include "console.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)
#include "FreeRTOS.h"
#include "task.h"
#include "actuators/actuator_tasks.h"
#include "sensors/sensor_tasks.h"
#endif

int main(void)
{
    console_init();
    console_write("ekf-hardware-validation boot\r\n");

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)
    if (!sensor_tasks_start())
    {
        console_write("sensor subsystem startup failed\r\n");
        for (;;)
        {
        }
    }

    if (!actuator_tasks_start())
    {
        console_write("actuator subsystem startup failed\r\n");
        for (;;)
        {
        }
    }

    console_write("starting scheduler\r\n");
    vTaskStartScheduler();

    for (;;)
    {
    }
#else
    console_write("host hello world\n");
    return 0;
#endif
}
