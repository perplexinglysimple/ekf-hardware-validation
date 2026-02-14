#include "sensors/tmp102_sensor.h"

#include <stddef.h>
#include <stdint.h>

#include "platform_i2c.h"

#define TMP102_REG_TEMP      0x00u
#define TMP102_REG_CONFIG    0x01u
#define TMP102_ADDR_DEFAULT  0x48u

static uint8_t g_tmp102Address = TMP102_ADDR_DEFAULT;
static bool g_tmp102Initialized = false;

bool tmp102_sensor_init(unsigned char i2c_address)
{
    uint8_t address = (uint8_t) i2c_address;
    uint8_t config[2] = {0};

    g_tmp102Address = address;
    g_tmp102Initialized = platform_i2c0_read_reg(g_tmp102Address, TMP102_REG_CONFIG, config, 2u);

    return g_tmp102Initialized;
}

bool tmp102_sensor_read(float* temperature_c)
{
    uint8_t raw[2] = {0};
    int16_t sample = 0;

    if ((temperature_c == NULL) || (!g_tmp102Initialized))
    {
        return false;
    }

    if (!platform_i2c0_read_reg(g_tmp102Address, TMP102_REG_TEMP, raw, 2u))
    {
        return false;
    }

    sample = (int16_t) ((((int16_t) raw[0]) << 8) | raw[1]);
    sample >>= 4;

    if ((sample & 0x0800) != 0)
    {
        sample |= (int16_t) 0xF000;
    }

    *temperature_c = (float) sample * 0.0625f;
    return true;
}


