#include "platform_uart.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "freertos_compat.h"
#include "queue.h"
#include "inc/tm4c123gh6pm.h"

#define UART1_NVIC_EN0_BIT      (1u << 6)
#define UART1_NVIC_PRI1_SHIFT   21u
#define UART1_NVIC_PRI1_MASK    (0x7u << UART1_NVIC_PRI1_SHIFT)
#define UART1_RX_QUEUE_LENGTH   256u

typedef struct uart1_ctx_s
{
    bool initialized;
    QueueHandle_t rxQueue;
    StaticQueue_t rxQueueControl;
    uint8_t rxQueueStorage[UART1_RX_QUEUE_LENGTH];
} uart1_ctx_t;

static uart1_ctx_t g_uart1 = {0};

static uint32_t compute_brd_x64(uint32_t baudrate)
{
    if (baudrate == 0u)
    {
        return 0u;
    }

    return ((16000000u * 4u) + (baudrate / 2u)) / baudrate;
}

void UART1_Handler(void)
{
    uint32_t mis = UART1_MIS_R;
    BaseType_t higherPriorityTaskWoken = pdFALSE;

    UART1_ICR_R = mis;

    if ((mis & (UART_IM_RXIM | UART_IM_RTIM)) != 0u)
    {
        while ((UART1_FR_R & UART_FR_RXFE) == 0u)
        {
            uint8_t byte = (uint8_t) (UART1_DR_R & 0xFFu);
            if (g_uart1.rxQueue != NULL)
            {
                (void) xQueueSendFromISR(g_uart1.rxQueue, &byte, &higherPriorityTaskWoken);
            }
        }
    }

    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

bool platform_uart1_init(uint32_t baudrate)
{
    uint32_t brd_x64;
    uint32_t ibrd;
    uint32_t fbrd;

    if (baudrate == 0u)
    {
        return false;
    }

    brd_x64 = compute_brd_x64(baudrate);
    ibrd = brd_x64 / 64u;
    fbrd = brd_x64 % 64u;

    if (g_uart1.rxQueue == NULL)
    {
        g_uart1.rxQueue =
            xQueueCreateStatic(UART1_RX_QUEUE_LENGTH, sizeof(uint8_t), g_uart1.rxQueueStorage, &g_uart1.rxQueueControl);
    }
    else
    {
        (void) xQueueReset(g_uart1.rxQueue);
    }

    if (g_uart1.rxQueue == NULL)
    {
        return false;
    }

    SYSCTL_RCGCUART_R |= 0x02u;
    SYSCTL_RCGCGPIO_R |= 0x02u;

    volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
    (void) delay;

    GPIO_PORTB_AFSEL_R |= 0x03u;
    GPIO_PORTB_DEN_R |= 0x03u;
    GPIO_PORTB_AMSEL_R &= ~0x03u;
    GPIO_PORTB_PCTL_R = (GPIO_PORTB_PCTL_R & 0xFFFFFF00u) | 0x00000011u;

    UART1_CTL_R &= ~0x01u;
    UART1_CC_R = 0x00u;
    UART1_IBRD_R = ibrd;
    UART1_FBRD_R = fbrd;
    UART1_LCRH_R = 0x60u;

    UART1_ICR_R = 0x7FFu;
    UART1_IM_R = UART_IM_RXIM | UART_IM_RTIM;
    NVIC_PRI1_R = (NVIC_PRI1_R & ~UART1_NVIC_PRI1_MASK) |
                  ((configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY & 0x7u) << UART1_NVIC_PRI1_SHIFT);
    NVIC_EN0_R |= UART1_NVIC_EN0_BIT;

    UART1_CTL_R = 0x301u;

    g_uart1.initialized = true;
    return true;
}

bool platform_uart1_read_byte(uint8_t* out_byte)
{
    if ((!g_uart1.initialized) || (out_byte == NULL) || (g_uart1.rxQueue == NULL))
    {
        return false;
    }

    return xQueueReceive(g_uart1.rxQueue, out_byte, 0) == pdTRUE;
}

void platform_uart1_write(const uint8_t* data, uint32_t len)
{
    uint32_t i;

    if ((data == NULL) || (len == 0u))
    {
        return;
    }

    for (i = 0u; i < len; ++i)
    {
        while ((UART1_FR_R & UART_FR_TXFF) != 0u)
        {
            ;
        }
        UART1_DR_R = data[i];
    }
}

#else

bool platform_uart1_init(uint32_t baudrate)
{
    (void) baudrate;
    return false;
}

bool platform_uart1_read_byte(uint8_t* out_byte)
{
    (void) out_byte;
    return false;
}

void platform_uart1_write(const uint8_t* data, uint32_t len)
{
    (void) data;
    (void) len;
}

#endif
