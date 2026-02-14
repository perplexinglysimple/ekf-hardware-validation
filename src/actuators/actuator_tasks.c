#include "actuators/actuator_tasks.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <stdio.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "freertos_compat.h"
#include "console.h"
#include "platform_servo.h"

#define ACTUATOR_RETRY_MS          500u
#define RUDDER_SWEEP_PERIOD_MS     50u
#define RUDDER_SERVO_RANGE_DEG     270u
#define RUDDER_SWEEP_MIN_DEG       30u
#define RUDDER_SWEEP_MAX_DEG       240u
#define RUDDER_SWEEP_STEP_DEG      1u
#define RUDDER_PULSE_MIN_US        500u
#define RUDDER_PULSE_MAX_US        2500u

#define TASK_STACK_SMALL_WORDS     256u

static bool g_servoInitialized = false;

static StaticTask_t g_rudderTaskTcb;
static StackType_t g_rudderTaskStack[TASK_STACK_SMALL_WORDS];

static void actuator_log(const char* text)
{
    if (text != NULL)
    {
        console_write(text);
    }
}

static bool motor_init(void)
{
    /* Motor control hardware is not integrated yet; reserve the init slot now. */
    actuator_log("Motor init ok (stub)\r\n");
    return true;
}

static bool servo_init(void)
{
    g_servoInitialized = platform_servo_rudder_init();
    if (g_servoInitialized)
    {
        actuator_log("Rudder servo init ok\r\n");
    }

    return g_servoInitialized;
}

static uint16_t rudder_angle_to_pulse_us(uint16_t angle_deg)
{
    uint32_t spanUs;
    uint32_t pulseUs;

    if (angle_deg > RUDDER_SERVO_RANGE_DEG)
    {
        angle_deg = RUDDER_SERVO_RANGE_DEG;
    }

    spanUs = (uint32_t) (RUDDER_PULSE_MAX_US - RUDDER_PULSE_MIN_US);
    pulseUs = RUDDER_PULSE_MIN_US +
              (((uint32_t) angle_deg * spanUs) + (RUDDER_SERVO_RANGE_DEG / 2u)) / RUDDER_SERVO_RANGE_DEG;
    return (uint16_t) pulseUs;
}

static void rudder_servo_task(void* arg)
{
    TickType_t lastWake = xTaskGetTickCount();
    int32_t angleDeg = (int32_t) RUDDER_SWEEP_MIN_DEG;
    int32_t stepDeg = (int32_t) RUDDER_SWEEP_STEP_DEG;
    uint32_t initFailCount = 0u;
    char line[96];

    (void) arg;

    for (;;)
    {
        if (!g_servoInitialized)
        {
            g_servoInitialized = servo_init();
            if (!g_servoInitialized)
            {
                ++initFailCount;
                if ((initFailCount % 10u) == 0u)
                {
                    actuator_log("Rudder servo init retry\r\n");
                }

                vTaskDelay(pdMS_TO_TICKS(ACTUATOR_RETRY_MS));
                lastWake = xTaskGetTickCount();
                continue;
            }

            initFailCount = 0u;
        }

        if (!platform_servo_rudder_set_pulse_us(rudder_angle_to_pulse_us((uint16_t) angleDeg)))
        {
            g_servoInitialized = false;
            actuator_log("Rudder servo write failure\r\n");
            continue;
        }

        if ((angleDeg == (int32_t) RUDDER_SWEEP_MIN_DEG) || (angleDeg == (int32_t) RUDDER_SWEEP_MAX_DEG))
        {
            (void) snprintf(line,
                            sizeof(line),
                            "[RUDDER] angle=%ld deg tick=%lu\r\n",
                            (long) angleDeg,
                            (unsigned long) xTaskGetTickCount());
            actuator_log(line);
        }

        angleDeg += stepDeg;
        if (angleDeg >= (int32_t) RUDDER_SWEEP_MAX_DEG)
        {
            angleDeg = (int32_t) RUDDER_SWEEP_MAX_DEG;
            stepDeg = -((int32_t) RUDDER_SWEEP_STEP_DEG);
        }
        else if (angleDeg <= (int32_t) RUDDER_SWEEP_MIN_DEG)
        {
            angleDeg = (int32_t) RUDDER_SWEEP_MIN_DEG;
            stepDeg = (int32_t) RUDDER_SWEEP_STEP_DEG;
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(RUDDER_SWEEP_PERIOD_MS));
    }
}

bool actuator_tasks_start(void)
{
    TaskHandle_t rudderHandle;

    if (!motor_init())
    {
        actuator_log("Motor init failed\r\n");
        return false;
    }

    if (!servo_init())
    {
        actuator_log("Rudder servo init failed at startup, task will retry\r\n");
    }

    rudderHandle = xTaskCreateStatic(rudder_servo_task,
                                     "rudder",
                                     TASK_STACK_SMALL_WORDS,
                                     NULL,
                                     tskIDLE_PRIORITY + 1,
                                     g_rudderTaskStack,
                                     &g_rudderTaskTcb);
    if (rudderHandle == NULL)
    {
        actuator_log("Actuator task create failed\r\n");
        return false;
    }

    actuator_log("Actuator tasks started\r\n");
    return true;
}

#else

bool actuator_tasks_start(void)
{
    return false;
}

#endif
