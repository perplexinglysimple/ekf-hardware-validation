#ifndef FREERTOS_COMPAT_H
#define FREERTOS_COMPAT_H

#include <stdint.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"

/*
 * FreeRTOS V8.x in this repository does not provide static allocation APIs
 * (StaticTask_t, StaticQueue_t, xTaskCreateStatic, xQueueCreateStatic).
 * Provide thin compatibility wrappers so newer-style application code builds.
 */
#if (tskKERNEL_VERSION_MAJOR < 9)

typedef struct StaticTaskCompatTag
{
    uint8_t reserved;
} StaticTask_t;

typedef struct StaticQueueCompatTag
{
    uint8_t reserved;
} StaticQueue_t;

typedef struct StaticSemaphoreCompatTag
{
    uint8_t reserved;
} StaticSemaphore_t;

static inline TaskHandle_t xTaskCreateStatic(TaskFunction_t pxTaskCode,
                                             const char* pcName,
                                             uint32_t ulStackDepth,
                                             void* pvParameters,
                                             UBaseType_t uxPriority,
                                             StackType_t* puxStackBuffer,
                                             StaticTask_t* pxTaskBuffer)
{
    TaskHandle_t handle = NULL;

    (void) puxStackBuffer;
    (void) pxTaskBuffer;

    if (xTaskCreate(pxTaskCode, pcName, (uint16_t) ulStackDepth, pvParameters, uxPriority, &handle) != pdPASS)
    {
        return NULL;
    }

    return handle;
}

static inline QueueHandle_t xQueueCreateStatic(UBaseType_t uxQueueLength,
                                               UBaseType_t uxItemSize,
                                               uint8_t* pucQueueStorage,
                                               StaticQueue_t* pxQueueBuffer)
{
    (void) pucQueueStorage;
    (void) pxQueueBuffer;
    return xQueueCreate(uxQueueLength, uxItemSize);
}

static inline SemaphoreHandle_t xSemaphoreCreateMutexStatic(StaticSemaphore_t* pxMutexBuffer)
{
    (void) pxMutexBuffer;
    return xSemaphoreCreateMutex();
}

static inline SemaphoreHandle_t xSemaphoreCreateBinaryStatic(StaticSemaphore_t* pxSemaphoreBuffer)
{
    (void) pxSemaphoreBuffer;
    return xSemaphoreCreateBinary();
}

#endif

#endif
