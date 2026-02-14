#include "storage/sd_log.h"

#if (defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)) && (!defined(HW_USE_FATFS) || (HW_USE_FATFS != 0))

#include <stddef.h>
#include <stdint.h>

#include "ff.h"
#include "storage/sd_card.h"

typedef struct sd_log_stream_cfg_s
{
    const char* path;
    const char* header;
} sd_log_stream_cfg_t;

typedef struct sd_log_stream_state_s
{
    FIL file;
    uint32_t linesSinceSync;
} sd_log_stream_state_t;

typedef struct sd_log_ctx_s
{
    bool ready;
    FATFS fs;
    sd_log_stream_state_t streams[SD_LOG_STREAM_COUNT];
    const char* lastError;
    uint32_t lastCode;
} sd_log_ctx_t;

static sd_log_ctx_t g_sdLog = {0};

static const sd_log_stream_cfg_t g_sdLogStreams[SD_LOG_STREAM_COUNT] =
{
    {"logs/system.log", NULL},
    {"logs/tmp102.csv", "tick_ms,temperature_c\r\n"},
    {"logs/bmp384.csv", "tick_ms,temperature_c,pressure_pa\r\n"},
    {"logs/icm20948.csv",
     "tick_ms,accel_x_mps2,accel_y_mps2,accel_z_mps2,gyro_x_dps,gyro_y_dps,gyro_z_dps,temperature_c,"
     "accel_raw_x,accel_raw_y,accel_raw_z,gyro_raw_x,gyro_raw_y,gyro_raw_z,temperature_raw,"
     "mag_raw_x,mag_raw_y,mag_raw_z,mag_valid\r\n"},
    {"logs/sam_m8q.csv",
     "tick_ms,valid_fix,fix_type,satellites,latitude_deg,longitude_deg,altitude_m,speed_mps,course_deg,hdop\r\n"},
    {"logs/ekf.csv",
     "tick_ms,valid,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,ref_lat_deg,ref_lon_deg,sats,hdop\r\n"}
};

static void sd_log_set_error(const char* error, uint32_t code)
{
    g_sdLog.lastError = (error != NULL) ? error : "unknown";
    g_sdLog.lastCode = code;
}

static bool sd_log_write_raw(sd_log_stream_t stream, const char* text, bool countSync)
{
    FRESULT fr;
    sd_log_stream_state_t* streamState;
    UINT written = 0u;
    size_t len = 0u;

    if ((text == NULL) || (stream >= SD_LOG_STREAM_COUNT))
    {
        return false;
    }

    if ((!g_sdLog.ready) && countSync)
    {
        return false;
    }

    streamState = &g_sdLog.streams[(uint32_t) stream];

    while (text[len] != '\0')
    {
        ++len;
    }

    fr = f_write(&streamState->file, text, (UINT) len, &written);
    if ((fr != FR_OK) || (written != (UINT) len))
    {
        g_sdLog.ready = false;
        sd_log_set_error("f_write failed", (uint32_t) fr);
        return false;
    }

    if (!countSync)
    {
        return true;
    }

    streamState->linesSinceSync++;
    if (streamState->linesSinceSync >= 16u)
    {
        fr = f_sync(&streamState->file);
        if (fr != FR_OK)
        {
            g_sdLog.ready = false;
            sd_log_set_error("f_sync failed", (uint32_t) fr);
            return false;
        }
        streamState->linesSinceSync = 0u;
    }

    return true;
}

static bool sd_log_open_stream(sd_log_stream_t stream)
{
    FRESULT fr;
    sd_log_stream_state_t* streamState = &g_sdLog.streams[(uint32_t) stream];
    const sd_log_stream_cfg_t* streamCfg = &g_sdLogStreams[(uint32_t) stream];
    FSIZE_t fileSize;

    streamState->linesSinceSync = 0u;

    fr = f_open(&streamState->file, streamCfg->path, FA_OPEN_ALWAYS | FA_WRITE);
    if (fr != FR_OK)
    {
        sd_log_set_error("f_open stream failed", (uint32_t) fr);
        return false;
    }

    fileSize = f_size(&streamState->file);
    fr = f_lseek(&streamState->file, fileSize);
    if (fr != FR_OK)
    {
        (void) f_close(&streamState->file);
        sd_log_set_error("f_lseek end failed", (uint32_t) fr);
        return false;
    }

    if ((fileSize == 0u) && (streamCfg->header != NULL))
    {
        if (!sd_log_write_raw(stream, streamCfg->header, false))
        {
            (void) f_close(&streamState->file);
            return false;
        }
    }

    return true;
}

static void sd_log_close_all_streams(void)
{
    uint32_t i;
    for (i = 0u; i < (uint32_t) SD_LOG_STREAM_COUNT; ++i)
    {
        (void) f_close(&g_sdLog.streams[i].file);
        g_sdLog.streams[i].linesSinceSync = 0u;
    }
}

bool sd_log_init(void)
{
    FRESULT fr;
    uint32_t i;

    g_sdLog.ready = false;
    sd_log_set_error("init not started", 0u);
    sd_log_close_all_streams();

    if (!sd_card_init())
    {
        sd_log_set_error(sd_card_last_error(), sd_card_last_code());
        return false;
    }

    fr = f_mount(&g_sdLog.fs, "", 1);
    if (fr != FR_OK)
    {
        sd_log_set_error("f_mount failed", (uint32_t) fr);
        return false;
    }

    fr = f_mkdir("logs");
    if ((fr != FR_OK) && (fr != FR_EXIST))
    {
        sd_log_set_error("f_mkdir logs failed", (uint32_t) fr);
        return false;
    }

    for (i = 0u; i < (uint32_t) SD_LOG_STREAM_COUNT; ++i)
    {
        if (!sd_log_open_stream((sd_log_stream_t) i))
        {
            sd_log_close_all_streams();
            return false;
        }
    }

    g_sdLog.ready = true;
    sd_log_set_error("ok", 0u);
    return true;
}

bool sd_log_write_line(const char* text)
{
    return sd_log_write_raw(SD_LOG_STREAM_SYSTEM, text, true);
}

bool sd_log_write_stream(sd_log_stream_t stream, const char* text)
{
    return sd_log_write_raw(stream, text, true);
}

bool sd_log_flush(void)
{
    FRESULT fr;
    uint32_t i;

    if (!g_sdLog.ready)
    {
        return false;
    }

    for (i = 0u; i < (uint32_t) SD_LOG_STREAM_COUNT; ++i)
    {
        fr = f_sync(&g_sdLog.streams[i].file);
        if (fr != FR_OK)
        {
            g_sdLog.ready = false;
            sd_log_set_error("f_sync flush failed", (uint32_t) fr);
            return false;
        }
        g_sdLog.streams[i].linesSinceSync = 0u;
    }
    return true;
}

bool sd_log_is_ready(void)
{
    return g_sdLog.ready;
}

const char* sd_log_last_error(void)
{
    return g_sdLog.lastError;
}

uint32_t sd_log_last_code(void)
{
    return g_sdLog.lastCode;
}

#else

bool sd_log_init(void)
{
    return false;
}

bool sd_log_write_line(const char* text)
{
    (void) text;
    return false;
}

bool sd_log_write_stream(sd_log_stream_t stream, const char* text)
{
    (void) stream;
    (void) text;
    return false;
}

bool sd_log_flush(void)
{
    return false;
}

bool sd_log_is_ready(void)
{
    return false;
}

const char* sd_log_last_error(void)
{
    return "sd log disabled at build time";
}

uint32_t sd_log_last_code(void)
{
    return 0u;
}

#endif
