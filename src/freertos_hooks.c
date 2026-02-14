#include "FreeRTOS.h"
#include "task.h"
#include "console.h"

void vApplicationStackOverflowHook(TaskHandle_t xTask, char* pcTaskName)
{
    (void) xTask;
    console_write("FreeRTOS stack overflow\r\n");
    if ((pcTaskName != NULL) && (pcTaskName[0] != '\0'))
    {
        console_write("Task: ");
        console_write(pcTaskName);
        console_write("\r\n");
    }

    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}

void vApplicationMallocFailedHook(void)
{
    console_write("FreeRTOS malloc failed\r\n");
    taskDISABLE_INTERRUPTS();
    for (;;)
    {
    }
}
