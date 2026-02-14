#include "sensors/bmp384_sensor.h"

#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "platform_i2c.h"

#include "../third_party/bmp3/bmp3.h"

typedef struct bmp384_ctx_s
{
    uint8_t i2c_address;
    bool initialized;
    struct bmp3_dev dev;
} bmp384_ctx_t;

static bmp384_ctx_t g_bmp = {0};

static BMP3_INTF_RET_TYPE bmp384_i2c_read(uint8_t reg_addr, uint8_t* reg_data, uint32_t len, void* intf_ptr)
{
    uint8_t address = *((uint8_t*) intf_ptr);
    return platform_i2c0_read_reg(address, reg_addr, reg_data, len) ? BMP3_INTF_RET_SUCCESS : (BMP3_INTF_RET_TYPE) -1;
}

static BMP3_INTF_RET_TYPE bmp384_i2c_write(uint8_t reg_addr, const uint8_t* reg_data, uint32_t len, void* intf_ptr)
{
    uint8_t address = *((uint8_t*) intf_ptr);
    return platform_i2c0_write_reg(address, reg_addr, reg_data, len) ? BMP3_INTF_RET_SUCCESS : (BMP3_INTF_RET_TYPE) -1;
}

static void bmp384_delay_us(uint32_t period_us, void* intf_ptr)
{
    (void) intf_ptr;

    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        volatile uint32_t loops = period_us * 4u;
        while (loops > 0u)
        {
            --loops;
        }
        return;
    }

    vTaskDelay(pdMS_TO_TICKS((period_us + 999u) / 1000u));
}

bool bmp384_sensor_init(unsigned char i2c_address)
{
    int8_t rslt;
    uint16_t settingsMask;
    struct bmp3_settings settings;

    memset(&g_bmp, 0, sizeof(g_bmp));
    g_bmp.i2c_address = (uint8_t) i2c_address;

    g_bmp.dev.intf = BMP3_I2C_INTF;
    g_bmp.dev.intf_ptr = &g_bmp.i2c_address;
    g_bmp.dev.read = bmp384_i2c_read;
    g_bmp.dev.write = bmp384_i2c_write;
    g_bmp.dev.delay_us = bmp384_delay_us;

    rslt = bmp3_init(&g_bmp.dev);
    if (rslt != BMP3_OK)
    {
        return false;
    }

    memset(&settings, 0, sizeof(settings));
    settings.press_en = BMP3_ENABLE;
    settings.temp_en = BMP3_ENABLE;
    settings.odr_filter.press_os = BMP3_OVERSAMPLING_4X;
    settings.odr_filter.temp_os = BMP3_OVERSAMPLING_2X;
    settings.odr_filter.iir_filter = BMP3_IIR_FILTER_COEFF_3;
    settings.odr_filter.odr = BMP3_ODR_25_HZ;
    settings.int_settings.output_mode = BMP3_INT_PIN_PUSH_PULL;
    settings.int_settings.level = BMP3_INT_PIN_ACTIVE_HIGH;
    settings.int_settings.latch = BMP3_INT_PIN_NON_LATCH;
    settings.int_settings.drdy_en = BMP3_ENABLE;

    settingsMask = BMP3_SEL_PRESS_EN | BMP3_SEL_TEMP_EN | BMP3_SEL_PRESS_OS | BMP3_SEL_TEMP_OS | BMP3_SEL_IIR_FILTER |
                   BMP3_SEL_ODR | BMP3_SEL_OUTPUT_MODE | BMP3_SEL_LEVEL | BMP3_SEL_LATCH | BMP3_SEL_DRDY_EN;

    rslt = bmp3_set_sensor_settings(settingsMask, &settings, &g_bmp.dev);
    if (rslt != BMP3_OK)
    {
        return false;
    }

    settings.op_mode = BMP3_MODE_NORMAL;
    rslt = bmp3_set_op_mode(&settings, &g_bmp.dev);
    if (rslt != BMP3_OK)
    {
        return false;
    }

    g_bmp.initialized = true;
    return true;
}

bool bmp384_sensor_read(float* temperature_c, float* pressure_pa)
{
    int8_t rslt;
    struct bmp3_data data;

    if ((!g_bmp.initialized) || (temperature_c == NULL) || (pressure_pa == NULL))
    {
        return false;
    }

    rslt = bmp3_get_sensor_data(BMP3_PRESS_TEMP, &data, &g_bmp.dev);
    if (rslt != BMP3_OK)
    {
        return false;
    }

    *temperature_c = (float) data.temperature;
    *pressure_pa = (float) data.pressure;

    return true;
}
