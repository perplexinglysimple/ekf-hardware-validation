#include "sensors/icm20948_sensor.h"

#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "platform_i2c.h"

#define ICM20948_I2C_ADDR_0       0x68u
#define ICM20948_WHO_AM_I         0xEAu

#define ICM20948_REG_BANK_SEL     0x7Fu
#define ICM20948_REG_WHO_AM_I     0x00u
#define ICM20948_REG_USER_CTRL    0x03u
#define ICM20948_REG_PWR_MGMT_1   0x06u
#define ICM20948_REG_PWR_MGMT_2   0x07u
#define ICM20948_REG_INT_PIN_CFG  0x0Fu
#define ICM20948_REG_INT_ENABLE_1 0x11u
#define ICM20948_REG_I2C_MST_STATUS 0x17u
#define ICM20948_REG_INT_STATUS_1 0x1Au
#define ICM20948_REG_ACCEL_XOUT_H 0x2Du
#define ICM20948_REG_GYRO_SMPLRT  0x00u
#define ICM20948_REG_ACCEL_SMPLRT_H 0x10u
#define ICM20948_REG_ACCEL_SMPLRT_L 0x11u
#define ICM20948_REG_I2C_MST_CTRL 0x01u
#define ICM20948_REG_I2C_SLV0_ADDR 0x03u
#define ICM20948_REG_I2C_SLV0_REG  0x04u
#define ICM20948_REG_I2C_SLV0_CTRL 0x05u
#define ICM20948_REG_I2C_SLV4_ADDR 0x13u
#define ICM20948_REG_I2C_SLV4_REG  0x14u
#define ICM20948_REG_I2C_SLV4_CTRL 0x15u
#define ICM20948_REG_I2C_SLV4_DO   0x16u
#define ICM20948_REG_I2C_SLV4_DI   0x17u

#define ICM20948_BANK_0           0u
#define ICM20948_BANK_2           2u
#define ICM20948_BANK_3           3u

#define ICM20948_INT_ANYRD_2CLEAR 0x10u
#define ICM20948_INT_RAW_DRDY_EN  0x01u
#define ICM20948_USER_CTRL_I2C_MST_RST 0x02u
#define ICM20948_USER_CTRL_I2C_MST_EN 0x20u
#define ICM20948_I2C_MST_CTRL_CLK_345KHZ 0x07u
#define ICM20948_I2C_MST_CTRL_P_NSR 0x10u
#define ICM20948_I2C_SLV_CTRL_EN 0x80u
#define ICM20948_I2C_SLV_CTRL_LEN_MASK 0x0Fu
#define ICM20948_I2C_SLV4_CTRL_EN 0x80u
#define ICM20948_I2C_MST_STATUS_PERIPH4_NACK 0x10u
#define ICM20948_I2C_MST_STATUS_PERIPH4_DONE 0x40u
#define ICM20948_AK09916_READ_ADDR (AK09916_I2C_ADDR | 0x80u)
#define ICM20948_AK09916_WRITE_ADDR (AK09916_I2C_ADDR)
#define ICM20948_AUX_TXN_MAX_POLLS 1000u

#define ICM20948_GYRO_DIV_50HZ    21u
#define ICM20948_ACCEL_DIV_50HZ   22u

#define AK09916_I2C_ADDR          0x0Cu
#define AK09916_REG_WIA1          0x00u
#define AK09916_REG_WIA2          0x01u
#define AK09916_REG_ST1           0x10u
#define AK09916_REG_HXL           0x11u
#define AK09916_REG_ST2           0x18u
#define AK09916_REG_CNTL2         0x31u
#define AK09916_REG_CNTL3         0x32u

#define AK09916_WIA1_VALUE        0x48u
#define AK09916_WIA2_VALUE        0x09u
#define AK09916_ST1_DRDY          0x01u
#define AK09916_ST2_HOFL          0x08u
#define AK09916_MODE_POWER_DOWN   0x00u
#define AK09916_MODE_CONT_50HZ    0x06u
#define AK09916_CNTL3_SRST        0x01u
#define AK09916_RESET_DELAY_MS    2u
#define AK09916_STARTUP_DELAY_MS  10u
#define AK09916_STARTUP_RETRIES   10u
#define AK09916_STREAM_LEN        9u

typedef struct icm20948_ctx_s
{
    uint8_t address;
    uint8_t bank;
    bool initialized;
    bool magAvailable;
} icm20948_ctx_t;

static icm20948_ctx_t g_icm = {0};
static const char* g_lastInitError = "init not started";

static void icm20948_set_init_error(const char* error)
{
    if (error != NULL)
    {
        g_lastInitError = error;
    }
}

static bool icm20948_delay_ms(uint32_t delay_ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        volatile uint32_t loops = delay_ms * 5000u;
        while (loops > 0u)
        {
            --loops;
        }
        return true;
    }

    vTaskDelay(pdMS_TO_TICKS(delay_ms));
    return true;
}

static bool icm20948_select_bank(uint8_t bank)
{
    uint8_t value;

    if (g_icm.bank == bank)
    {
        return true;
    }

    value = (uint8_t) ((bank & 0x03u) << 4);
    if (!platform_i2c0_write_reg(g_icm.address, ICM20948_REG_BANK_SEL, &value, 1u))
    {
        return false;
    }

    g_icm.bank = bank;
    return true;
}

static bool icm20948_read_reg(uint8_t bank, uint8_t reg, uint8_t* data, uint32_t len)
{
    if (!icm20948_select_bank(bank))
    {
        return false;
    }

    return platform_i2c0_read_reg(g_icm.address, reg, data, len);
}

static bool icm20948_write_reg(uint8_t bank, uint8_t reg, uint8_t value)
{
    if (!icm20948_select_bank(bank))
    {
        return false;
    }

    return platform_i2c0_write_reg(g_icm.address, reg, &value, 1u);
}

static bool icm20948_update_user_ctrl(uint8_t clear_mask, uint8_t set_mask)
{
    uint8_t userCtrl = 0u;

    if (!icm20948_read_reg(ICM20948_BANK_0, ICM20948_REG_USER_CTRL, &userCtrl, 1u))
    {
        return false;
    }

    userCtrl = (uint8_t) ((userCtrl & (uint8_t) ~clear_mask) | set_mask);
    return icm20948_write_reg(ICM20948_BANK_0, ICM20948_REG_USER_CTRL, userCtrl);
}

static bool icm20948_enable_i2c_master(void)
{
    uint8_t mstCtrl = ICM20948_I2C_MST_CTRL_CLK_345KHZ | ICM20948_I2C_MST_CTRL_P_NSR;

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_MST_CTRL, mstCtrl))
    {
        return false;
    }

    return icm20948_update_user_ctrl(0u, ICM20948_USER_CTRL_I2C_MST_EN);
}

static bool icm20948_reset_i2c_master(void)
{
    return icm20948_update_user_ctrl(0u, ICM20948_USER_CTRL_I2C_MST_RST);
}

static bool icm20948_aux_periph4_txn(uint8_t addr_8bit, uint8_t reg, uint8_t* data, bool read)
{
    uint8_t ctrl = ICM20948_I2C_SLV4_CTRL_EN;
    uint8_t status = 0u;
    uint32_t polls = 0u;

    if (data == NULL)
    {
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV4_ADDR, addr_8bit))
    {
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV4_REG, reg))
    {
        return false;
    }

    if (!read)
    {
        if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV4_DO, *data))
        {
            return false;
        }
    }

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV4_CTRL, ctrl))
    {
        return false;
    }

    while (polls < ICM20948_AUX_TXN_MAX_POLLS)
    {
        if (!icm20948_read_reg(ICM20948_BANK_0, ICM20948_REG_I2C_MST_STATUS, &status, 1u))
        {
            return false;
        }

        if ((status & ICM20948_I2C_MST_STATUS_PERIPH4_DONE) != 0u)
        {
            break;
        }

        ++polls;
    }

    if (((status & ICM20948_I2C_MST_STATUS_PERIPH4_DONE) == 0u) ||
        ((status & ICM20948_I2C_MST_STATUS_PERIPH4_NACK) != 0u))
    {
        return false;
    }

    if (read)
    {
        return icm20948_read_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV4_DI, data, 1u);
    }

    return true;
}

static bool ak09916_read_reg(uint8_t reg, uint8_t* data, uint32_t len)
{
    uint32_t i;

    if ((data == NULL) || (len == 0u))
    {
        return false;
    }

    for (i = 0u; i < len; ++i)
    {
        if (!icm20948_aux_periph4_txn(ICM20948_AK09916_READ_ADDR, (uint8_t) (reg + (uint8_t) i), &data[i], true))
        {
            return false;
        }
    }

    return true;
}

static bool ak09916_write_reg(uint8_t reg, uint8_t value)
{
    uint8_t writeValue = value;
    return icm20948_aux_periph4_txn(ICM20948_AK09916_WRITE_ADDR, reg, &writeValue, false);
}

static bool ak09916_configure_stream(void)
{
    uint8_t slv0Ctrl = ICM20948_I2C_SLV_CTRL_EN | (AK09916_STREAM_LEN & ICM20948_I2C_SLV_CTRL_LEN_MASK);

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV0_ADDR, ICM20948_AK09916_READ_ADDR))
    {
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV0_REG, AK09916_REG_ST1))
    {
        return false;
    }

    return icm20948_write_reg(ICM20948_BANK_3, ICM20948_REG_I2C_SLV0_CTRL, slv0Ctrl);
}

static bool ak09916_init(void)
{
    uint8_t attempt = 0u;

    if (!icm20948_enable_i2c_master())
    {
        icm20948_set_init_error("ak09916 i2c master enable failed");
        return false;
    }

    for (attempt = 0u; attempt < AK09916_STARTUP_RETRIES; ++attempt)
    {
        uint8_t wia[2] = {0};

        if (!icm20948_reset_i2c_master())
        {
            icm20948_set_init_error("ak09916 i2c master reset failed");
            return false;
        }

        (void) icm20948_delay_ms(AK09916_RESET_DELAY_MS);

        if (!ak09916_read_reg(AK09916_REG_WIA1, wia, 2u))
        {
            icm20948_set_init_error("ak09916 wia read failed");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        if ((wia[0] != AK09916_WIA1_VALUE) || (wia[1] != AK09916_WIA2_VALUE))
        {
            icm20948_set_init_error("ak09916 wia mismatch");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        if (!ak09916_write_reg(AK09916_REG_CNTL3, AK09916_CNTL3_SRST))
        {
            icm20948_set_init_error("ak09916 soft reset write failed");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        (void) icm20948_delay_ms(AK09916_RESET_DELAY_MS);

        if (!ak09916_write_reg(AK09916_REG_CNTL2, AK09916_MODE_POWER_DOWN))
        {
            icm20948_set_init_error("ak09916 power down write failed");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        (void) icm20948_delay_ms(AK09916_RESET_DELAY_MS);

        if (!ak09916_write_reg(AK09916_REG_CNTL2, AK09916_MODE_CONT_50HZ))
        {
            icm20948_set_init_error("ak09916 cont mode write failed");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        if (!ak09916_configure_stream())
        {
            icm20948_set_init_error("ak09916 stream config failed");
            (void) icm20948_delay_ms(AK09916_STARTUP_DELAY_MS);
            continue;
        }

        return true;
    }

    icm20948_set_init_error("ak09916 startup failed after retries");
    return false;
}

const char* icm20948_sensor_last_init_error(void)
{
    return g_lastInitError;
}

bool icm20948_sensor_init(unsigned char i2c_address)
{
    uint8_t whoAmI = 0;
    uint8_t clear = 0;
    uint8_t address = (uint8_t) i2c_address;

    g_icm.address = address;
    g_icm.bank = 0xFFu;
    g_icm.initialized = false;
    g_icm.magAvailable = false;
    icm20948_set_init_error("icm init in progress");

    if (!icm20948_read_reg(ICM20948_BANK_0, ICM20948_REG_WHO_AM_I, &whoAmI, 1u))
    {
        icm20948_set_init_error("who_am_i read failed");
        return false;
    }

    if (whoAmI != ICM20948_WHO_AM_I)
    {
        icm20948_set_init_error("who_am_i mismatch");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_0, ICM20948_REG_PWR_MGMT_1, 0x80u))
    {
        icm20948_set_init_error("pwr_mgmt_1 reset write failed");
        return false;
    }

    (void) icm20948_delay_ms(100u);

    if (!icm20948_write_reg(ICM20948_BANK_0, ICM20948_REG_PWR_MGMT_1, 0x01u))
    {
        icm20948_set_init_error("pwr_mgmt_1 wake write failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_0, ICM20948_REG_PWR_MGMT_2, 0x00u))
    {
        icm20948_set_init_error("pwr_mgmt_2 write failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_2, ICM20948_REG_GYRO_SMPLRT, ICM20948_GYRO_DIV_50HZ))
    {
        icm20948_set_init_error("gyro sample rate write failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_2, ICM20948_REG_ACCEL_SMPLRT_H, 0x00u))
    {
        icm20948_set_init_error("accel sample rate high write failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_2, ICM20948_REG_ACCEL_SMPLRT_L, ICM20948_ACCEL_DIV_50HZ))
    {
        icm20948_set_init_error("accel sample rate low write failed");
        return false;
    }

    if (!icm20948_update_user_ctrl(ICM20948_USER_CTRL_I2C_MST_EN, 0u))
    {
        icm20948_set_init_error("user_ctrl i2c master disable failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_0,
                            ICM20948_REG_INT_PIN_CFG,
                            ICM20948_INT_ANYRD_2CLEAR))
    {
        icm20948_set_init_error("int pin cfg write failed");
        return false;
    }

    if (!icm20948_write_reg(ICM20948_BANK_0, ICM20948_REG_INT_ENABLE_1, ICM20948_INT_RAW_DRDY_EN))
    {
        icm20948_set_init_error("int enable write failed");
        return false;
    }

    if (!icm20948_read_reg(ICM20948_BANK_0, ICM20948_REG_INT_STATUS_1, &clear, 1u))
    {
        icm20948_set_init_error("int status read failed");
        return false;
    }

    (void) icm20948_select_bank(ICM20948_BANK_0);

    if (!ak09916_init())
    {
        return false;
    }

    g_icm.magAvailable = true;
    g_icm.initialized = true;
    icm20948_set_init_error("none");
    return true;
}

bool icm20948_sensor_read(float accel_mps2[3],
                          float gyro_dps[3],
                          float* temperature_c,
                          int16_t accel_raw[3],
                          int16_t gyro_raw[3],
                          int16_t* temperature_raw,
                          int16_t mag_raw[3],
                          bool* mag_valid)
{
    uint8_t raw[14u + AK09916_STREAM_LEN] = {0};
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
    int16_t temp;

    if ((!g_icm.initialized) || (accel_mps2 == NULL) || (gyro_dps == NULL) || (temperature_c == NULL))
    {
        return false;
    }

    if (mag_valid != NULL)
    {
        *mag_valid = false;
    }

    if (!icm20948_read_reg(ICM20948_BANK_0,
                           ICM20948_REG_ACCEL_XOUT_H,
                           raw,
                           (uint32_t) (14u + AK09916_STREAM_LEN)))
    {
        return false;
    }

    ax = (int16_t) ((((int16_t) raw[0]) << 8) | raw[1]);
    ay = (int16_t) ((((int16_t) raw[2]) << 8) | raw[3]);
    az = (int16_t) ((((int16_t) raw[4]) << 8) | raw[5]);
    gx = (int16_t) ((((int16_t) raw[6]) << 8) | raw[7]);
    gy = (int16_t) ((((int16_t) raw[8]) << 8) | raw[9]);
    gz = (int16_t) ((((int16_t) raw[10]) << 8) | raw[11]);
    temp = (int16_t) ((((int16_t) raw[12]) << 8) | raw[13]);

    accel_mps2[0] = ((float) ax / 16384.0f) * 9.80665f;
    accel_mps2[1] = ((float) ay / 16384.0f) * 9.80665f;
    accel_mps2[2] = ((float) az / 16384.0f) * 9.80665f;

    gyro_dps[0] = (float) gx / 131.0f;
    gyro_dps[1] = (float) gy / 131.0f;
    gyro_dps[2] = (float) gz / 131.0f;

    *temperature_c = ((float) temp / 333.87f) + 21.0f;

    if (accel_raw != NULL)
    {
        accel_raw[0] = ax;
        accel_raw[1] = ay;
        accel_raw[2] = az;
    }

    if (gyro_raw != NULL)
    {
        gyro_raw[0] = gx;
        gyro_raw[1] = gy;
        gyro_raw[2] = gz;
    }

    if (temperature_raw != NULL)
    {
        *temperature_raw = temp;
    }

    if ((mag_raw != NULL) && (mag_valid != NULL) && g_icm.magAvailable)
    {
        uint8_t st1 = raw[14];
        uint8_t st2 = raw[22];

        (void) st1;

        /*
         * In continuous SLV0 streaming mode, ST1.DRDY can be 0 at the exact host read instant
         * even when EXT_SENS_DATA contains a usable sample. Treat no-overflow data as valid.
         */
        if ((st2 & AK09916_ST2_HOFL) == 0u)
        {
            int16_t mx = (int16_t) ((((int16_t) raw[16]) << 8) | raw[15]);
            int16_t my = (int16_t) ((((int16_t) raw[18]) << 8) | raw[17]);
            int16_t mz = (int16_t) ((((int16_t) raw[20]) << 8) | raw[19]);

            mag_raw[0] = mx;
            mag_raw[1] = my;
            mag_raw[2] = mz;
            *mag_valid = true;
        }
    }

    return true;
}


