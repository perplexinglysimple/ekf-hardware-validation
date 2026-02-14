#include "storage/sd_card.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <string.h>

#include "platform_spi.h"

#define SD_CMD0      0u
#define SD_CMD8      8u
#define SD_CMD17     17u
#define SD_CMD24     24u
#define SD_CMD55     55u
#define SD_CMD58     58u
#define SD_ACMD41    41u

#define SD_R1_IDLE   0x01u

#define SD_TOKEN_START_BLOCK   0xFEu

#define SD_SPI_INIT_HZ         400000u
#define SD_SPI_RUN_HZ          8000000u
#define SD_CMD0_RETRIES        16u

typedef struct sd_card_ctx_s
{
    bool initialized;
    bool highCapacity;
    const char* lastError;
    uint32_t lastCode;
} sd_card_ctx_t;

static sd_card_ctx_t g_sd = {0};

static void sd_set_error(const char* error, uint32_t code)
{
    g_sd.lastError = (error != NULL) ? error : "unknown";
    g_sd.lastCode = code;
}

static uint8_t sd_spi_xfer(uint8_t value)
{
    return platform_spi0_transfer(value);
}

static void sd_clock_idle(uint32_t bytes)
{
    uint32_t i;

    for (i = 0u; i < bytes; ++i)
    {
        (void) sd_spi_xfer(0xFFu);
    }
}

static bool sd_wait_ready(uint32_t cycles)
{
    uint32_t i;

    for (i = 0u; i < cycles; ++i)
    {
        if (sd_spi_xfer(0xFFu) == 0xFFu)
        {
            return true;
        }
    }

    return false;
}

static bool sd_select(void)
{
    platform_spi0_cs_assert();
    return sd_wait_ready(50000u);
}

static void sd_deselect(void)
{
    platform_spi0_cs_deassert();
    (void) sd_spi_xfer(0xFFu);
}

static uint8_t sd_send_cmd(uint8_t cmd, uint32_t arg, uint8_t* resp, uint32_t respLen)
{
    uint8_t packet[6];
    uint8_t r1 = 0xFFu;
    uint32_t i;

    platform_spi0_cs_assert();
    if ((cmd != SD_CMD0) && !sd_wait_ready(50000u))
    {
        sd_deselect();
        return 0xFFu;
    }

    /* One idle byte before command frame is recommended by many cards. */
    (void) sd_spi_xfer(0xFFu);

    packet[0] = (uint8_t) (0x40u | cmd);
    packet[1] = (uint8_t) ((arg >> 24) & 0xFFu);
    packet[2] = (uint8_t) ((arg >> 16) & 0xFFu);
    packet[3] = (uint8_t) ((arg >> 8) & 0xFFu);
    packet[4] = (uint8_t) (arg & 0xFFu);
    packet[5] = 0x01u;

    if (cmd == SD_CMD0)
    {
        packet[5] = 0x95u;
    }
    else if (cmd == SD_CMD8)
    {
        packet[5] = 0x87u;
    }

    for (i = 0u; i < sizeof(packet); ++i)
    {
        (void) sd_spi_xfer(packet[i]);
    }

    for (i = 0u; i < 10u; ++i)
    {
        r1 = sd_spi_xfer(0xFFu);
        if ((r1 & 0x80u) == 0u)
        {
            break;
        }
    }

    if ((resp != NULL) && (respLen > 0u))
    {
        for (i = 0u; i < respLen; ++i)
        {
            resp[i] = sd_spi_xfer(0xFFu);
        }
    }

    return r1;
}

bool sd_card_init(void)
{
    uint8_t r7[4] = {0};
    uint8_t ocr[4] = {0};
    uint8_t r1 = 0xFFu;
    uint32_t cmd0Try;
    uint32_t i;

    memset(&g_sd, 0, sizeof(g_sd));
    sd_set_error("sd init in progress", 0u);

    if (!platform_spi0_init(SD_SPI_INIT_HZ))
    {
        sd_set_error("spi0 init failed", 0u);
        return false;
    }

    sd_deselect();
    sd_clock_idle(16u);

    r1 = sd_send_cmd(SD_CMD0, 0u, NULL, 0u);
    for (cmd0Try = 0u; cmd0Try < SD_CMD0_RETRIES; ++cmd0Try)
    {
        r1 = sd_send_cmd(SD_CMD0, 0u, NULL, 0u);
        sd_deselect();
        if (r1 == SD_R1_IDLE)
        {
            break;
        }
        sd_clock_idle(2u);
    }

    if (r1 != SD_R1_IDLE)
    {
        sd_set_error("cmd0 failed", (uint32_t) r1);
        return false;
    }

    r1 = sd_send_cmd(SD_CMD8, 0x000001AAu, r7, sizeof(r7));
    if (r1 != SD_R1_IDLE)
    {
        sd_deselect();
        sd_set_error("cmd8 failed", (uint32_t) r1);
        return false;
    }

    if ((r7[2] != 0x01u) || (r7[3] != 0xAAu))
    {
        sd_deselect();
        sd_set_error("cmd8 voltage/check pattern mismatch", (uint32_t) ((r7[2] << 8) | r7[3]));
        return false;
    }
    sd_deselect();

    for (i = 0u; i < 2000u; ++i)
    {
        (void) sd_send_cmd(SD_CMD55, 0u, NULL, 0u);
        sd_deselect();

        r1 = sd_send_cmd(SD_ACMD41, 0x40000000u, NULL, 0u);
        if (r1 == 0x00u)
        {
            sd_deselect();
            break;
        }
        sd_deselect();

        if (i == 1999u)
        {
            sd_set_error("acmd41 timeout", (uint32_t) r1);
            return false;
        }
    }

    r1 = sd_send_cmd(SD_CMD58, 0u, ocr, sizeof(ocr));
    if (r1 != 0x00u)
    {
        sd_deselect();
        sd_set_error("cmd58 failed", (uint32_t) r1);
        return false;
    }
    sd_deselect();

    g_sd.highCapacity = (ocr[0] & 0x40u) != 0u;
    g_sd.initialized = platform_spi0_set_bitrate(SD_SPI_RUN_HZ);
    if (!g_sd.initialized)
    {
        sd_set_error("spi0 run bitrate set failed", 0u);
        return false;
    }

    sd_set_error("ok", 0u);

    return g_sd.initialized;
}

bool sd_card_write_block(uint32_t lba, const uint8_t data[512])
{
    uint8_t resp;
    uint32_t addr = lba;
    uint32_t i;

    if ((!g_sd.initialized) || (data == NULL))
    {
        return false;
    }

    if (!g_sd.highCapacity)
    {
        addr = lba << 9;
    }

    resp = sd_send_cmd(SD_CMD24, addr, NULL, 0u);
    if (resp != 0x00u)
    {
        sd_deselect();
        return false;
    }

    (void) sd_spi_xfer(0xFFu);
    (void) sd_spi_xfer(SD_TOKEN_START_BLOCK);

    for (i = 0u; i < 512u; ++i)
    {
        (void) sd_spi_xfer(data[i]);
    }

    (void) sd_spi_xfer(0xFFu);
    (void) sd_spi_xfer(0xFFu);

    resp = sd_spi_xfer(0xFFu);
    if ((resp & 0x1Fu) != 0x05u)
    {
        sd_deselect();
        return false;
    }

    if (!sd_wait_ready(200000u))
    {
        sd_deselect();
        return false;
    }

    sd_deselect();
    return true;
}

bool sd_card_read_block(uint32_t lba, uint8_t data[512])
{
    uint8_t token;
    uint32_t addr = lba;
    uint32_t i;
    uint32_t j;

    if ((!g_sd.initialized) || (data == NULL))
    {
        return false;
    }

    if (!g_sd.highCapacity)
    {
        addr = lba << 9;
    }

    if (sd_send_cmd(SD_CMD17, addr, NULL, 0u) != 0x00u)
    {
        sd_deselect();
        return false;
    }

    for (i = 0u; i < 200000u; ++i)
    {
        token = sd_spi_xfer(0xFFu);
        if (token == SD_TOKEN_START_BLOCK)
        {
            for (j = 0u; j < 512u; ++j)
            {
                data[j] = sd_spi_xfer(0xFFu);
            }

            (void) sd_spi_xfer(0xFFu);
            (void) sd_spi_xfer(0xFFu);
            sd_deselect();
            return true;
        }
    }

    sd_deselect();
    return false;
}

bool sd_card_is_initialized(void)
{
    return g_sd.initialized;
}

const char* sd_card_last_error(void)
{
    return g_sd.lastError;
}

uint32_t sd_card_last_code(void)
{
    return g_sd.lastCode;
}

#else

bool sd_card_init(void)
{
    return false;
}

bool sd_card_read_block(uint32_t lba, uint8_t data[512])
{
    (void) lba;
    (void) data;
    return false;
}

bool sd_card_write_block(uint32_t lba, const uint8_t data[512])
{
    (void) lba;
    (void) data;
    return false;
}

bool sd_card_is_initialized(void)
{
    return false;
}

const char* sd_card_last_error(void)
{
    return "sd card disabled at build time";
}

uint32_t sd_card_last_code(void)
{
    return 0u;
}

#endif
