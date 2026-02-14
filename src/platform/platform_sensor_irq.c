#include "platform_sensor_irq.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include "FreeRTOS.h"
#include "freertos_compat.h"
#include "semphr.h"
#include "inc/tm4c123gh6pm.h"

#define GPIOE_NVIC_EN0_BIT            (1u << 4)
#define GPIOE_NVIC_PRI1_SHIFT         5u
#define GPIOE_NVIC_PRI1_MASK          (0x7u << GPIOE_NVIC_PRI1_SHIFT)

#define SENSOR_IRQ_ICM_PIN_MASK       (1u << 1) /* PE1 */
#define SENSOR_IRQ_BMP_PIN_MASK       (1u << 2) /* PE2 */

static StaticSemaphore_t g_bmpReadyStorage;
static SemaphoreHandle_t g_bmpReadySem = NULL;

static StaticSemaphore_t g_icmReadyStorage;
static SemaphoreHandle_t g_icmReadySem = NULL;

void GPIOE_Handler(void)
{
    uint32_t status = GPIO_PORTE_MIS_R;
    BaseType_t higherPriorityTaskWoken = pdFALSE;

    GPIO_PORTE_ICR_R = status;

    if ((status & SENSOR_IRQ_BMP_PIN_MASK) != 0u)
    {
        if (g_bmpReadySem != NULL)
        {
            (void) xSemaphoreGiveFromISR(g_bmpReadySem, &higherPriorityTaskWoken);
        }
    }

    if ((status & SENSOR_IRQ_ICM_PIN_MASK) != 0u)
    {
        if (g_icmReadySem != NULL)
        {
            (void) xSemaphoreGiveFromISR(g_icmReadySem, &higherPriorityTaskWoken);
        }
    }

    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

bool platform_sensor_irq_init(void)
{
    SYSCTL_RCGCGPIO_R |= 0x10u;

    volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
    (void) delay;

    GPIO_PORTE_DIR_R &= ~(SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    GPIO_PORTE_DEN_R |= (SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    GPIO_PORTE_AFSEL_R &= ~(SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    GPIO_PORTE_AMSEL_R &= ~(SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);

    GPIO_PORTE_IS_R &= ~(SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    GPIO_PORTE_IBE_R &= ~(SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    GPIO_PORTE_IEV_R |= (SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);

    GPIO_PORTE_ICR_R = (SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);

    if (g_bmpReadySem == NULL)
    {
        g_bmpReadySem = xSemaphoreCreateBinaryStatic(&g_bmpReadyStorage);
    }

    if (g_icmReadySem == NULL)
    {
        g_icmReadySem = xSemaphoreCreateBinaryStatic(&g_icmReadyStorage);
    }

    if ((g_bmpReadySem == NULL) || (g_icmReadySem == NULL))
    {
        return false;
    }

    (void) xSemaphoreTake(g_bmpReadySem, 0);
    (void) xSemaphoreTake(g_icmReadySem, 0);

    /*
     * GPIOE ISR calls FreeRTOS FromISR APIs, so its priority must be
     * at or below configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY.
     */
    NVIC_PRI1_R = (NVIC_PRI1_R & ~GPIOE_NVIC_PRI1_MASK) |
                  ((configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY & 0x7u) << GPIOE_NVIC_PRI1_SHIFT);

    GPIO_PORTE_IM_R |= (SENSOR_IRQ_BMP_PIN_MASK | SENSOR_IRQ_ICM_PIN_MASK);
    NVIC_EN0_R |= GPIOE_NVIC_EN0_BIT;

    return true;
}

bool platform_sensor_wait(sensor_irq_source_t source, uint32_t timeout_ms)
{
    SemaphoreHandle_t sem = NULL;

    switch (source)
    {
        case SENSOR_IRQ_BMP384:
            sem = g_bmpReadySem;
            break;

        case SENSOR_IRQ_ICM20948:
            sem = g_icmReadySem;
            break;

        default:
            return false;
    }

    if (sem == NULL)
    {
        return false;
    }

    return xSemaphoreTake(sem, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

#else

bool platform_sensor_irq_init(void)
{
    return false;
}

bool platform_sensor_wait(sensor_irq_source_t source, uint32_t timeout_ms)
{
    (void) source;
    (void) timeout_ms;
    return false;
}

#endif
