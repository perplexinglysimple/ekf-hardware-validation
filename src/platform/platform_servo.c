#include "platform_servo.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include "inc/tm4c123gh6pm.h"

#define RUDDER_PWM_FREQ_HZ         50u
#define RUDDER_PWM_CLOCK_HZ        250000u /* 16 MHz system clock with PWM divider /64. */
#define RUDDER_PWM_DIV_ENABLE_BIT  (1u << 20)
#define RUDDER_PWM_DIV_SHIFT       17u
#define RUDDER_PWM_DIV_MASK        (0x7u << RUDDER_PWM_DIV_SHIFT)
#define RUDDER_PWM_DIV_64          (0x5u << RUDDER_PWM_DIV_SHIFT)

#define RUDDER_GPIO_PIN            (1u << 6)    /* PB6 -> M0PWM0 */
#define RUDDER_GPIO_PCTL_MASK      (0xFu << 24) /* PB6 nibble */
#define RUDDER_GPIO_PCTL_M0PWM0    (0x4u << 24)

#define RUDDER_PULSE_MIN_US        500u
#define RUDDER_PULSE_MAX_US        2500u

static bool g_rudderInitialized = false;
static uint32_t g_rudderLoad = 0u;

static uint32_t rudder_pulse_counts(uint16_t pulse_us)
{
    return (((uint32_t) pulse_us * RUDDER_PWM_CLOCK_HZ) + 500000u) / 1000000u;
}

static uint32_t rudder_cmpa_from_pulse_us(uint16_t pulse_us)
{
    uint32_t pulseCounts = rudder_pulse_counts(pulse_us);

    if (pulseCounts >= g_rudderLoad)
    {
        return 0u;
    }

    return g_rudderLoad - pulseCounts;
}

bool platform_servo_rudder_init(void)
{
    uint16_t centerPulseUs;
    uint32_t periodCounts = RUDDER_PWM_CLOCK_HZ / RUDDER_PWM_FREQ_HZ;

    if (periodCounts < 4u)
    {
        return false;
    }

    if (g_rudderInitialized)
    {
        return true;
    }

    g_rudderLoad = periodCounts - 1u;
    centerPulseUs = (uint16_t) ((RUDDER_PULSE_MIN_US + RUDDER_PULSE_MAX_US) / 2u);

    SYSCTL_RCGCPWM_R |= 0x01u;
    SYSCTL_RCGCGPIO_R |= 0x02u;

    SYSCTL_RCC_R |= RUDDER_PWM_DIV_ENABLE_BIT;
    SYSCTL_RCC_R = (SYSCTL_RCC_R & ~RUDDER_PWM_DIV_MASK) | RUDDER_PWM_DIV_64;

    {
        volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
        (void) delay;
    }

    GPIO_PORTB_AFSEL_R |= RUDDER_GPIO_PIN;
    GPIO_PORTB_DIR_R |= RUDDER_GPIO_PIN;
    GPIO_PORTB_DEN_R |= RUDDER_GPIO_PIN;
    GPIO_PORTB_AMSEL_R &= ~RUDDER_GPIO_PIN;
    GPIO_PORTB_PCTL_R = (GPIO_PORTB_PCTL_R & ~RUDDER_GPIO_PCTL_MASK) | RUDDER_GPIO_PCTL_M0PWM0;

    PWM0_0_CTL_R = 0u;
    PWM0_0_GENA_R = 0x0000008Cu; /* Drive high on LOAD, low on CMPA while counting down. */
    PWM0_0_LOAD_R = g_rudderLoad;
    PWM0_0_CMPA_R = rudder_cmpa_from_pulse_us(centerPulseUs);
    PWM0_0_CTL_R = 0x00000001u;
    PWM0_ENABLE_R |= 0x00000001u;

    g_rudderInitialized = true;
    return true;
}

bool platform_servo_rudder_set_pulse_us(uint16_t pulse_us)
{
    if (!g_rudderInitialized)
    {
        return false;
    }

    if (pulse_us < RUDDER_PULSE_MIN_US)
    {
        pulse_us = RUDDER_PULSE_MIN_US;
    }
    else if (pulse_us > RUDDER_PULSE_MAX_US)
    {
        pulse_us = RUDDER_PULSE_MAX_US;
    }

    PWM0_0_CMPA_R = rudder_cmpa_from_pulse_us(pulse_us);
    return true;
}

#else

bool platform_servo_rudder_init(void)
{
    return false;
}

bool platform_servo_rudder_set_pulse_us(uint16_t pulse_us)
{
    (void) pulse_us;
    return false;
}

#endif
