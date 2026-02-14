#include "console.h"

#include <stddef.h>

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <stdint.h>
#include "inc/tm4c123gh6pm.h"

static void uart0_write_char(char c)
{
    while ((UART0_FR_R & UART_FR_TXFF) != 0u)
    {
        ;
    }
    UART0_DR_R = (uint32_t) c;
}

void console_init(void)
{
    /* Enable UART0 and GPIOA clocks. */
    SYSCTL_RCGCUART_R |= 0x01u;
    SYSCTL_RCGCGPIO_R |= 0x01u;

    /* Small delay to allow clocks to settle. */
    volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
    (void) delay;

    /* Configure PA0/PA1 for UART0. */
    GPIO_PORTA_AFSEL_R |= 0x03u;
    GPIO_PORTA_DEN_R |= 0x03u;
    GPIO_PORTA_AMSEL_R &= ~0x03u;
    GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & 0xFFFFFF00u) | 0x00000011u;

    /* Configure UART0 for 115200-8-N-1 at 16 MHz system clock. */
    UART0_CTL_R &= ~0x01u;
    UART0_IBRD_R = 8u;
    UART0_FBRD_R = 44u;
    UART0_LCRH_R = 0x60u;
    UART0_CTL_R = 0x301u;
}

void console_write(const char* str)
{
    if (str == NULL)
    {
        return;
    }

    while (*str != '\0')
    {
        if (*str == '\n')
        {
            uart0_write_char('\r');
        }
        uart0_write_char(*str);
        ++str;
    }
}

#else

#include <stdio.h>

void console_init(void)
{
}

void console_write(const char* str)
{
    if (str == NULL)
    {
        return;
    }
    fputs(str, stdout);
    fflush(stdout);
}

#endif
