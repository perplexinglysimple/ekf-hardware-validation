#include "platform_spi.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include "inc/tm4c123gh6pm.h"

#define SSI0_CR1_SSE       0x02u
#define SSI0_CR1_MS        0x04u

#define SSI0_SR_TNF        0x02u
#define SSI0_SR_RNE        0x04u
#define SSI0_SR_BSY        0x10u

#define GPIOA_SSI0_MASK    0x34u /* PA2, PA4, PA5 */
#define GPIOA_CS_MASK      0x08u /* PA3 */

static bool g_spi0Init = false;

static bool spi0_set_clk(uint32_t bit_rate_hz)
{
    uint32_t bestCps = 0u;
    uint32_t bestScr = 0u;
    uint32_t bestRate = 0u;
    uint32_t cps;
    uint32_t scr;
    uint32_t rate;

    if (bit_rate_hz == 0u)
    {
        return false;
    }

    for (cps = 2u; cps <= 254u; cps += 2u)
    {
        scr = (16000000u / (cps * bit_rate_hz));
        if (scr > 0u)
        {
            --scr;
        }
        if (scr > 255u)
        {
            continue;
        }

        rate = 16000000u / (cps * (1u + scr));
        if ((rate <= bit_rate_hz) && (rate > bestRate))
        {
            bestRate = rate;
            bestCps = cps;
            bestScr = scr;
        }
    }

    if (bestRate == 0u)
    {
        bestCps = 254u;
        bestScr = 255u;
    }

    SSI0_CR1_R &= ~SSI0_CR1_SSE;
    SSI0_CPSR_R = bestCps;
    SSI0_CR0_R = (SSI0_CR0_R & ~0x0000FF00u) | ((bestScr & 0xFFu) << 8);
    SSI0_CR1_R |= SSI0_CR1_SSE;

    return true;
}

bool platform_spi0_init(uint32_t bit_rate_hz)
{
    SYSCTL_RCGCSSI_R |= 0x01u;
    SYSCTL_RCGCGPIO_R |= 0x01u;

    volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
    (void) delay;

    GPIO_PORTA_AFSEL_R |= GPIOA_SSI0_MASK;
    GPIO_PORTA_DEN_R |= (GPIOA_SSI0_MASK | GPIOA_CS_MASK);
    GPIO_PORTA_AMSEL_R &= ~(GPIOA_SSI0_MASK | GPIOA_CS_MASK);
    GPIO_PORTA_PCTL_R = (GPIO_PORTA_PCTL_R & 0xFF0F00FFu) | 0x00202200u;

    GPIO_PORTA_AFSEL_R &= ~GPIOA_CS_MASK;
    GPIO_PORTA_DIR_R |= GPIOA_CS_MASK;
    GPIO_PORTA_DATA_R |= GPIOA_CS_MASK;

    SSI0_CR1_R = 0u;
    SSI0_CC_R = 0u;
    SSI0_CR0_R = 0x00000007u;
    SSI0_CR1_R &= ~SSI0_CR1_MS;

    if (!spi0_set_clk(bit_rate_hz))
    {
        return false;
    }

    SSI0_CR1_R |= SSI0_CR1_SSE;
    g_spi0Init = true;
    return true;
}

bool platform_spi0_set_bitrate(uint32_t bit_rate_hz)
{
    if (!g_spi0Init)
    {
        return false;
    }

    return spi0_set_clk(bit_rate_hz);
}

void platform_spi0_cs_assert(void)
{
    GPIO_PORTA_DATA_R &= ~GPIOA_CS_MASK;
}

void platform_spi0_cs_deassert(void)
{
    while ((SSI0_SR_R & SSI0_SR_BSY) != 0u)
    {
        ;
    }
    GPIO_PORTA_DATA_R |= GPIOA_CS_MASK;
}

uint8_t platform_spi0_transfer(uint8_t tx_byte)
{
    while ((SSI0_SR_R & SSI0_SR_TNF) == 0u)
    {
        ;
    }
    SSI0_DR_R = tx_byte;

    while ((SSI0_SR_R & SSI0_SR_RNE) == 0u)
    {
        ;
    }

    return (uint8_t) (SSI0_DR_R & 0xFFu);
}

#else

bool platform_spi0_init(uint32_t bit_rate_hz)
{
    (void) bit_rate_hz;
    return false;
}

bool platform_spi0_set_bitrate(uint32_t bit_rate_hz)
{
    (void) bit_rate_hz;
    return false;
}

void platform_spi0_cs_assert(void)
{
}

void platform_spi0_cs_deassert(void)
{
}

uint8_t platform_spi0_transfer(uint8_t tx_byte)
{
    (void) tx_byte;
    return 0xFFu;
}

#endif
