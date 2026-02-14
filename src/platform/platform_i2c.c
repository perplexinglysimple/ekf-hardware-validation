#include "platform_i2c.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "freertos_compat.h"
#include "semphr.h"
#include "task.h"
#include "inc/tm4c123gh6pm.h"

#define I2C_TXN_TIMEOUT_MS  20u
#define I2C_TIMEOUT_LOOPS   200000u
#define I2C_RECOVERY_PULSES 9u

static StaticSemaphore_t g_i2cMutexStorage;
static SemaphoreHandle_t g_i2cMutex = NULL;

static bool i2c_has_error(uint32_t status)
{
    return (status & (I2C_MCS_ERROR | I2C_MCS_ADRACK | I2C_MCS_DATACK | I2C_MCS_ARBLST | I2C_MCS_CLKTO)) != 0u;
}

static void i2c_short_delay(void)
{
    volatile uint32_t loops = 64u;
    while (loops-- > 0u)
    {
    }
}

static bool i2c_wait_not_busy(void)
{
    uint32_t loops = I2C_TIMEOUT_LOOPS;
    while ((I2C0_MCS_R & I2C_MCS_BUSY) != 0u)
    {
        if (loops-- == 0u)
        {
            return false;
        }
    }

    return true;
}

static bool i2c_wait_bus_idle(void)
{
    uint32_t loops = I2C_TIMEOUT_LOOPS;
    while ((I2C0_MCS_R & I2C_MCS_BUSBSY) != 0u)
    {
        if (loops-- == 0u)
        {
            return false;
        }
    }

    return true;
}

static void i2c_abort_transfer(void)
{
    I2C0_MCS_R = I2C_MCS_STOP;
    (void) i2c_wait_not_busy();
}

static void i2c_controller_reinit(void)
{
    SYSCTL_SRI2C_R |= 0x01u;
    i2c_short_delay();
    SYSCTL_SRI2C_R &= ~0x01u;
    i2c_short_delay();

    I2C0_MCR_R = 0x10u;
    I2C0_MTPR_R = 7u;
    I2C0_MIMR_R = 0u;
    I2C0_MICR_R = 0x01u;
}

static void i2c_bus_recovery(void)
{
    uint32_t savedAfsel;
    uint32_t savedDen;
    uint32_t savedOdr;
    uint32_t savedDir;
    uint32_t savedPctl;
    uint32_t pulse;

    savedAfsel = GPIO_PORTB_AFSEL_R;
    savedDen = GPIO_PORTB_DEN_R;
    savedOdr = GPIO_PORTB_ODR_R;
    savedDir = GPIO_PORTB_DIR_R;
    savedPctl = GPIO_PORTB_PCTL_R;

    i2c_controller_reinit();

    GPIO_PORTB_AFSEL_R &= ~0x0Cu;
    GPIO_PORTB_PCTL_R &= ~0x0000FF00u;
    GPIO_PORTB_DEN_R |= 0x0Cu;
    GPIO_PORTB_ODR_R |= 0x0Cu;

    GPIO_PORTB_DIR_R |= 0x04u;
    GPIO_PORTB_DIR_R &= ~0x08u;

    GPIO_PORTB_DATA_R |= 0x0Cu;
    i2c_short_delay();

    for (pulse = 0u; pulse < I2C_RECOVERY_PULSES; ++pulse)
    {
        GPIO_PORTB_DATA_R |= 0x04u;
        i2c_short_delay();
        GPIO_PORTB_DATA_R &= ~0x04u;
        i2c_short_delay();
    }

    GPIO_PORTB_DIR_R |= 0x08u;
    GPIO_PORTB_DATA_R &= ~0x08u;
    i2c_short_delay();
    GPIO_PORTB_DATA_R |= 0x04u;
    i2c_short_delay();
    GPIO_PORTB_DATA_R |= 0x08u;
    i2c_short_delay();

    GPIO_PORTB_AFSEL_R = savedAfsel;
    GPIO_PORTB_DEN_R = savedDen;
    GPIO_PORTB_ODR_R = savedOdr;
    GPIO_PORTB_DIR_R = savedDir;
    GPIO_PORTB_PCTL_R = savedPctl;

    i2c_controller_reinit();
}

static bool i2c_lock(void)
{
    if (g_i2cMutex == NULL)
    {
        return false;
    }

    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        return true;
    }

    return xSemaphoreTake(g_i2cMutex, pdMS_TO_TICKS(I2C_TXN_TIMEOUT_MS)) == pdTRUE;
}

static void i2c_unlock(void)
{
    if ((g_i2cMutex != NULL) && (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED))
    {
        (void) xSemaphoreGive(g_i2cMutex);
    }
}

static bool i2c_write_locked(uint8_t address, const uint8_t* data, uint32_t len, bool issueStopOnLastByte)
{
    uint32_t status;
    uint32_t cmd;
    uint32_t i;

    if ((data == NULL) || (len == 0u))
    {
        return false;
    }

    I2C0_MSA_R = ((uint32_t) address << 1);
    I2C0_MDR_R = data[0];

    cmd = I2C_MCS_START | I2C_MCS_RUN;
    if ((len == 1u) && issueStopOnLastByte)
    {
        cmd |= I2C_MCS_STOP;
    }
    I2C0_MCS_R = cmd;

    if (!i2c_wait_not_busy())
    {
        i2c_abort_transfer();
        return false;
    }

    status = I2C0_MCS_R;
    if (i2c_has_error(status))
    {
        i2c_abort_transfer();
        return false;
    }

    for (i = 1u; i < len; ++i)
    {
        I2C0_MDR_R = data[i];

        cmd = I2C_MCS_RUN;
        if ((i == (len - 1u)) && issueStopOnLastByte)
        {
            cmd |= I2C_MCS_STOP;
        }
        I2C0_MCS_R = cmd;

        if (!i2c_wait_not_busy())
        {
            i2c_abort_transfer();
            return false;
        }

        status = I2C0_MCS_R;
        if (i2c_has_error(status))
        {
            i2c_abort_transfer();
            return false;
        }
    }

    return true;
}

static bool i2c_read_locked(uint8_t address, uint8_t* data, uint32_t len)
{
    uint32_t status;
    uint32_t cmd;
    uint32_t i;

    if ((data == NULL) || (len == 0u))
    {
        return false;
    }

    I2C0_MSA_R = ((uint32_t) address << 1) | 0x01u;

    if (len == 1u)
    {
        I2C0_MCS_R = I2C_MCS_START | I2C_MCS_RUN | I2C_MCS_STOP;
        if (!i2c_wait_not_busy())
        {
            i2c_abort_transfer();
            return false;
        }

        status = I2C0_MCS_R;
        if (i2c_has_error(status))
        {
            i2c_abort_transfer();
            return false;
        }

        data[0] = (uint8_t) (I2C0_MDR_R & 0xFFu);
        return true;
    }

    I2C0_MCS_R = I2C_MCS_START | I2C_MCS_RUN | I2C_MCS_ACK;
    if (!i2c_wait_not_busy())
    {
        i2c_abort_transfer();
        return false;
    }

    status = I2C0_MCS_R;
    if (i2c_has_error(status))
    {
        i2c_abort_transfer();
        return false;
    }

    data[0] = (uint8_t) (I2C0_MDR_R & 0xFFu);

    for (i = 1u; i < len; ++i)
    {
        cmd = I2C_MCS_RUN;
        if (i == (len - 1u))
        {
            cmd |= I2C_MCS_STOP;
        }
        else
        {
            cmd |= I2C_MCS_ACK;
        }

        I2C0_MCS_R = cmd;
        if (!i2c_wait_not_busy())
        {
            i2c_abort_transfer();
            return false;
        }

        status = I2C0_MCS_R;
        if (i2c_has_error(status))
        {
            i2c_abort_transfer();
            return false;
        }

        data[i] = (uint8_t) (I2C0_MDR_R & 0xFFu);
    }

    return true;
}

bool platform_i2c0_init(void)
{
    SYSCTL_RCGCI2C_R |= 0x01u;
    SYSCTL_RCGCGPIO_R |= 0x02u;

    volatile uint32_t delay = SYSCTL_RCGCGPIO_R;
    (void) delay;

    GPIO_PORTB_AFSEL_R |= 0x0Cu;
    GPIO_PORTB_DEN_R |= 0x0Cu;
    GPIO_PORTB_ODR_R |= 0x08u;
    GPIO_PORTB_AMSEL_R &= ~0x0Cu;
    GPIO_PORTB_PCTL_R = (GPIO_PORTB_PCTL_R & 0xFFFF00FFu) | 0x00003300u;

    I2C0_MCR_R = 0x10u;
    I2C0_MTPR_R = 7u;

    if (g_i2cMutex == NULL)
    {
        g_i2cMutex = xSemaphoreCreateMutexStatic(&g_i2cMutexStorage);
    }

    I2C0_MIMR_R = 0u;
    I2C0_MICR_R = 0x01u;

    return g_i2cMutex != NULL;
}

bool platform_i2c0_write(uint8_t address_7bit, const uint8_t* data, uint32_t len)
{
    bool ok;
    uint32_t attempt;

    if ((data == NULL) || (len == 0u))
    {
        return false;
    }

    if (!i2c_lock())
    {
        return false;
    }

    ok = false;
    for (attempt = 0u; attempt < 2u; ++attempt)
    {
        if (!i2c_wait_bus_idle())
        {
            i2c_bus_recovery();
            continue;
        }

        ok = i2c_write_locked(address_7bit, data, len, true);
        if (ok)
        {
            break;
        }

        i2c_bus_recovery();
    }

    i2c_unlock();
    return ok;
}

bool platform_i2c0_read(uint8_t address_7bit, uint8_t* data, uint32_t len)
{
    bool ok;
    uint32_t attempt;

    if ((data == NULL) || (len == 0u))
    {
        return false;
    }

    if (!i2c_lock())
    {
        return false;
    }

    ok = false;
    for (attempt = 0u; attempt < 2u; ++attempt)
    {
        if (!i2c_wait_bus_idle())
        {
            i2c_bus_recovery();
            continue;
        }

        ok = i2c_read_locked(address_7bit, data, len);
        if (ok)
        {
            break;
        }

        i2c_bus_recovery();
    }

    i2c_unlock();
    return ok;
}

bool platform_i2c0_write_read(uint8_t address_7bit,
                              const uint8_t* tx_data,
                              uint32_t tx_len,
                              uint8_t* rx_data,
                              uint32_t rx_len)
{
    bool ok;
    uint32_t attempt;

    if ((tx_len == 0u) && (rx_len == 0u))
    {
        return false;
    }

    if ((tx_len > 0u) && (tx_data == NULL))
    {
        return false;
    }

    if ((rx_len > 0u) && (rx_data == NULL))
    {
        return false;
    }

    if (!i2c_lock())
    {
        return false;
    }

    ok = false;
    for (attempt = 0u; attempt < 2u; ++attempt)
    {
        if (!i2c_wait_bus_idle())
        {
            i2c_bus_recovery();
            continue;
        }

        if (tx_len > 0u)
        {
            if (!i2c_write_locked(address_7bit, tx_data, tx_len, rx_len == 0u))
            {
                i2c_bus_recovery();
                continue;
            }
        }

        if (rx_len > 0u)
        {
            if (!i2c_read_locked(address_7bit, rx_data, rx_len))
            {
                i2c_bus_recovery();
                continue;
            }
        }

        ok = true;
        break;
    }

    i2c_unlock();
    return ok;
}

bool platform_i2c0_write_reg(uint8_t address_7bit, uint8_t reg, const uint8_t* data, uint32_t len)
{
    uint8_t local[17];

    if ((data == NULL) || (len == 0u) || (len > 16u))
    {
        return false;
    }

    local[0] = reg;
    memcpy(&local[1], data, len);

    return platform_i2c0_write(address_7bit, local, len + 1u);
}

bool platform_i2c0_read_reg(uint8_t address_7bit, uint8_t reg, uint8_t* data, uint32_t len)
{
    return platform_i2c0_write_read(address_7bit, &reg, 1u, data, len);
}

#else

bool platform_i2c0_init(void)
{
    return false;
}

bool platform_i2c0_write(uint8_t address_7bit, const uint8_t* data, uint32_t len)
{
    (void) address_7bit;
    (void) data;
    (void) len;
    return false;
}

bool platform_i2c0_read(uint8_t address_7bit, uint8_t* data, uint32_t len)
{
    (void) address_7bit;
    (void) data;
    (void) len;
    return false;
}

bool platform_i2c0_write_read(uint8_t address_7bit,
                              const uint8_t* tx_data,
                              uint32_t tx_len,
                              uint8_t* rx_data,
                              uint32_t rx_len)
{
    (void) address_7bit;
    (void) tx_data;
    (void) tx_len;
    (void) rx_data;
    (void) rx_len;
    return false;
}

bool platform_i2c0_write_reg(uint8_t address_7bit, uint8_t reg, const uint8_t* data, uint32_t len)
{
    (void) address_7bit;
    (void) reg;
    (void) data;
    (void) len;
    return false;
}

bool platform_i2c0_read_reg(uint8_t address_7bit, uint8_t reg, uint8_t* data, uint32_t len)
{
    (void) address_7bit;
    (void) reg;
    (void) data;
    (void) len;
    return false;
}

#endif
