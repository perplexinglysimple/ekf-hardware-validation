#include "sensors/sensor_tasks.h"

#if defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)

#include <stdio.h>
#include <string.h>

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"
#include "freertos_compat.h"
#include "console.h"
#include "platform_i2c.h"
#include "platform_sensor_irq.h"
#include "sensors/bmp384_sensor.h"
#include "sensors/ekf_fusion.h"
#include "sensors/icm20948_sensor.h"
#include "sensors/sam_m8q_sensor.h"
#include "sensors/sensor_types.h"
#include "sensors/tmp102_sensor.h"
#include "storage/sd_log.h"

#define TMP102_PERIOD_MS          1000u
#define SAM_M8Q_POLL_PERIOD_MS    20u
#define SENSOR_RETRY_MS           500u
#define BMP384_READY_TIMEOUT_MS   500u
#define ICM20948_READY_TIMEOUT_MS 500u

#define SENSOR_QUEUE_LENGTH       32u
#define EKF_LOG_PERIOD_MS         500u

#define TASK_STACK_SMALL_WORDS    256u
#define TASK_STACK_MED_WORDS      512u
#define TASK_STACK_LOG_WORDS      1536u

static QueueHandle_t g_sensorQueue = NULL;
static StaticQueue_t g_sensorQueueControlBlock;
static uint8_t g_sensorQueueStorage[SENSOR_QUEUE_LENGTH * sizeof(sensor_sample_t)];

static bool g_tmpAvailable = false;
static bool g_bmpAvailable = false;
static bool g_icmAvailable = false;
static bool g_gnssAvailable = false;
static bool g_sdLogAvailable = false;
static uint32_t g_queueDropCount = 0u;

static StaticTask_t g_tmpTaskTcb;
static StackType_t g_tmpTaskStack[TASK_STACK_SMALL_WORDS];

static StaticTask_t g_bmpTaskTcb;
static StackType_t g_bmpTaskStack[TASK_STACK_SMALL_WORDS];

static StaticTask_t g_icmTaskTcb;
static StackType_t g_icmTaskStack[TASK_STACK_MED_WORDS];

static StaticTask_t g_gnssTaskTcb;
static StackType_t g_gnssTaskStack[TASK_STACK_MED_WORDS];

static StaticTask_t g_logTaskTcb;
static StackType_t g_logTaskStack[TASK_STACK_LOG_WORDS];

static void sensor_log(const char* text)
{
    if (text != NULL)
    {
        console_write(text);

        if (g_sdLogAvailable && !sd_log_write_line(text))
        {
            g_sdLogAvailable = false;
            console_write("SD log write failure, disabling SD logging\r\n");
        }
    }
}

static void sensor_log_sample_line(const char* line)
{
    if (line == NULL)
    {
        return;
    }

    console_write(line);
}

static void sensor_log_csv_line(sd_log_stream_t stream, const char* line)
{
    if (line == NULL)
    {
        return;
    }

    if (g_sdLogAvailable && !sd_log_write_stream(stream, line))
    {
        g_sdLogAvailable = false;
        sensor_log("SD log write failure, disabling SD logging\r\n");
    }
}

static void sensor_publish(const sensor_sample_t* sample)
{
    if ((sample != NULL) && (g_sensorQueue != NULL))
    {
        if (xQueueSendToBack(g_sensorQueue, sample, 0) != pdPASS)
        {
            ++g_queueDropCount;
            if ((g_queueDropCount % 100u) == 0u)
            {
                sensor_log("Sensor queue drops\r\n");
            }
        }
    }
}

static void tmp102_task(void* arg)
{
    TickType_t lastWake = xTaskGetTickCount();
    sensor_sample_t sample;
    uint32_t initFailCount = 0u;

    (void) arg;
    memset(&sample, 0, sizeof(sample));

    for (;;)
    {
        if (!g_tmpAvailable)
        {
            g_tmpAvailable = tmp102_sensor_init(0x48u);
            if (!g_tmpAvailable)
            {
                ++initFailCount;
                if ((initFailCount % 10u) == 0u)
                {
                    sensor_log("TMP102 init retry\r\n");
                }
            }
        }

        if (g_tmpAvailable)
        {
            if (tmp102_sensor_read(&sample.data.tmp102.temperature_c))
            {
                sample.id = SENSOR_ID_TMP102;
                sample.tick_ms = (uint32_t) xTaskGetTickCount();
                sensor_publish(&sample);
            }
            else
            {
                g_tmpAvailable = false;
                sensor_log("TMP102 read failure\r\n");
            }
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(TMP102_PERIOD_MS));
    }
}

static void bmp384_task(void* arg)
{
    sensor_sample_t sample;
    uint32_t timeoutCount = 0;
    uint32_t initFailCount = 0;

    (void) arg;
    memset(&sample, 0, sizeof(sample));

    for (;;)
    {
        if (!g_bmpAvailable)
        {
            g_bmpAvailable = bmp384_sensor_init(0x76u) || bmp384_sensor_init(0x77u);
            if (!g_bmpAvailable)
            {
                ++initFailCount;
                if ((initFailCount % 10u) == 0u)
                {
                    sensor_log("BMP384 init retry\r\n");
                }
                vTaskDelay(pdMS_TO_TICKS(SENSOR_RETRY_MS));
                continue;
            }
        }

        if (!platform_sensor_wait(SENSOR_IRQ_BMP384, BMP384_READY_TIMEOUT_MS))
        {
            ++timeoutCount;
            if ((timeoutCount % 50u) == 0u)
            {
                sensor_log("BMP384 ready timeout\r\n");
            }
            continue;
        }

        timeoutCount = 0u;

        if (bmp384_sensor_read(&sample.data.bmp384.temperature_c, &sample.data.bmp384.pressure_pa))
        {
            sample.id = SENSOR_ID_BMP384;
            sample.tick_ms = (uint32_t) xTaskGetTickCount();
            sensor_publish(&sample);
        }
        else
        {
            g_bmpAvailable = false;
            sensor_log("BMP384 read failure\r\n");
        }
    }
}

static void icm20948_task(void* arg)
{
    sensor_sample_t sample;
    char initLine[128];
    uint32_t decimator = 0;
    uint32_t timeoutCount = 0;
    uint32_t initFailCount = 0;

    (void) arg;
    memset(&sample, 0, sizeof(sample));

    for (;;)
    {
        if (!g_icmAvailable)
        {
            g_icmAvailable = icm20948_sensor_init(0x68u) || icm20948_sensor_init(0x69u);
            if (!g_icmAvailable)
            {
                const char* initError = icm20948_sensor_last_init_error();

                ++initFailCount;
                if ((initFailCount % 10u) == 0u)
                {
                    if (initError != NULL)
                    {
                        (void) snprintf(initLine, sizeof(initLine), "ICM-20948 init retry (%s)\r\n", initError);
                        sensor_log(initLine);
                    }
                    else
                    {
                        sensor_log("ICM-20948 init retry\r\n");
                    }
                }
                vTaskDelay(pdMS_TO_TICKS(SENSOR_RETRY_MS));
                continue;
            }

            initFailCount = 0u;
            sensor_log("ICM-20948 init ok (mag enabled)\r\n");
        }

        if (!platform_sensor_wait(SENSOR_IRQ_ICM20948, ICM20948_READY_TIMEOUT_MS))
        {
            ++timeoutCount;
            if ((timeoutCount % 100u) == 0u)
            {
                sensor_log("ICM-20948 ready timeout\r\n");
            }
            continue;
        }

        timeoutCount = 0u;

        if (icm20948_sensor_read(sample.data.icm20948.accel_mps2,
                                 sample.data.icm20948.gyro_dps,
                                 &sample.data.icm20948.temperature_c,
                                 sample.data.icm20948.accel_raw,
                                 sample.data.icm20948.gyro_raw,
                                 &sample.data.icm20948.temperature_raw,
                                 sample.data.icm20948.mag_raw,
                                 &sample.data.icm20948.mag_valid))
        {
            /* Publish at 10 Hz to avoid flooding UART logs. */
            ++decimator;
            if ((decimator % 5u) == 0u)
            {
                sample.id = SENSOR_ID_ICM20948;
                sample.tick_ms = (uint32_t) xTaskGetTickCount();
                sensor_publish(&sample);
            }
        }
        else
        {
            g_icmAvailable = false;
            sensor_log("ICM-20948 read failure\r\n");
        }
    }
}

static void sam_m8q_task(void* arg)
{
    TickType_t lastWake = xTaskGetTickCount();
    sensor_sample_t sample;
    bool updated = false;

    (void) arg;
    memset(&sample, 0, sizeof(sample));

    for (;;)
    {
        if (!g_gnssAvailable)
        {
            g_gnssAvailable = sam_m8q_sensor_init(9600u);
        }

        if (g_gnssAvailable)
        {
            if (!sam_m8q_sensor_poll(&sample.data.sam_m8q, &updated))
            {
                g_gnssAvailable = false;
                sensor_log("SAM-M8Q poll failure\r\n");
            }
            else if (updated)
            {
                sample.id = SENSOR_ID_SAM_M8Q;
                sample.tick_ms = (uint32_t) xTaskGetTickCount();
                sensor_publish(&sample);
            }
        }

        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(SAM_M8Q_POLL_PERIOD_MS));
    }
}

static void sensor_log_task(void* arg)
{
    sensor_sample_t sample;
    ekf_fused_state_t fused;
    char line[320];
    char csvLine[384];
    uint32_t nextEkfLogTick = 0u;

    (void) arg;

    for (;;)
    {
        if (xQueueReceive(g_sensorQueue, &sample, portMAX_DELAY) != pdPASS)
        {
            continue;
        }

        if (ekf_fusion_ingest(&sample, &fused))
        {
            if ((nextEkfLogTick == 0u) || ((int32_t) (sample.tick_ms - nextEkfLogTick) >= 0))
            {
                (void) snprintf(line,
                                sizeof(line),
                                "[EKF] x=%.2fm y=%.2fm z=%.2fm vx=%.2fm/s vy=%.2fm/s vz=%.2fm/s tick=%lu\r\n",
                                fused.x_m,
                                fused.y_m,
                                fused.z_m,
                                fused.vx_mps,
                                fused.vy_mps,
                                fused.vz_mps,
                                (unsigned long) fused.tick_ms);
                sensor_log_sample_line(line);

                (void) snprintf(csvLine,
                                sizeof(csvLine),
                                "%lu,%u,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.8f,%.8f,%u,%.4f\r\n",
                                (unsigned long) fused.tick_ms,
                                fused.valid ? 1u : 0u,
                                fused.x_m,
                                fused.y_m,
                                fused.z_m,
                                fused.vx_mps,
                                fused.vy_mps,
                                fused.vz_mps,
                                fused.ref_lat_deg,
                                fused.ref_lon_deg,
                                fused.sats,
                                fused.hdop);
                sensor_log_csv_line(SD_LOG_STREAM_EKF, csvLine);
                nextEkfLogTick = sample.tick_ms + EKF_LOG_PERIOD_MS;
            }
        }

        switch (sample.id)
        {
            case SENSOR_ID_TMP102:
                (void) snprintf(line,
                                sizeof(line),
                                "[TMP102] t=%.2f C tick=%lu\r\n",
                                sample.data.tmp102.temperature_c,
                                (unsigned long) sample.tick_ms);
                sensor_log_sample_line(line);

                (void) snprintf(csvLine,
                                sizeof(csvLine),
                                "%lu,%.4f\r\n",
                                (unsigned long) sample.tick_ms,
                                sample.data.tmp102.temperature_c);
                sensor_log_csv_line(SD_LOG_STREAM_TMP102, csvLine);
                break;

            case SENSOR_ID_BMP384:
                (void) snprintf(line,
                                sizeof(line),
                                "[BMP384] t=%.2f C p=%.2f Pa tick=%lu\r\n",
                                sample.data.bmp384.temperature_c,
                                sample.data.bmp384.pressure_pa,
                                (unsigned long) sample.tick_ms);
                sensor_log_sample_line(line);

                (void) snprintf(csvLine,
                                sizeof(csvLine),
                                "%lu,%.4f,%.4f\r\n",
                                (unsigned long) sample.tick_ms,
                                sample.data.bmp384.temperature_c,
                                sample.data.bmp384.pressure_pa);
                sensor_log_csv_line(SD_LOG_STREAM_BMP384, csvLine);
                break;

            case SENSOR_ID_ICM20948:
                (void) snprintf(line,
                                sizeof(line),
                                "[ICM20948] ax=%.2f ay=%.2f az=%.2f gx=%.2f gy=%.2f gz=%.2f t=%.2f "
                                "axr=%d ayr=%d azr=%d gxr=%d gyr=%d gzr=%d tr=%d "
                                "mxr=%d myr=%d mzr=%d mag_valid=%u tick=%lu\r\n",
                                sample.data.icm20948.accel_mps2[0],
                                sample.data.icm20948.accel_mps2[1],
                                sample.data.icm20948.accel_mps2[2],
                                sample.data.icm20948.gyro_dps[0],
                                sample.data.icm20948.gyro_dps[1],
                                sample.data.icm20948.gyro_dps[2],
                                sample.data.icm20948.temperature_c,
                                sample.data.icm20948.accel_raw[0],
                                sample.data.icm20948.accel_raw[1],
                                sample.data.icm20948.accel_raw[2],
                                sample.data.icm20948.gyro_raw[0],
                                sample.data.icm20948.gyro_raw[1],
                                sample.data.icm20948.gyro_raw[2],
                                sample.data.icm20948.temperature_raw,
                                sample.data.icm20948.mag_raw[0],
                                sample.data.icm20948.mag_raw[1],
                                sample.data.icm20948.mag_raw[2],
                                sample.data.icm20948.mag_valid ? 1u : 0u,
                                (unsigned long) sample.tick_ms);
                sensor_log_sample_line(line);

                (void) snprintf(csvLine,
                                sizeof(csvLine),
                                "%lu,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u\r\n",
                                (unsigned long) sample.tick_ms,
                                sample.data.icm20948.accel_mps2[0],
                                sample.data.icm20948.accel_mps2[1],
                                sample.data.icm20948.accel_mps2[2],
                                sample.data.icm20948.gyro_dps[0],
                                sample.data.icm20948.gyro_dps[1],
                                sample.data.icm20948.gyro_dps[2],
                                sample.data.icm20948.temperature_c,
                                sample.data.icm20948.accel_raw[0],
                                sample.data.icm20948.accel_raw[1],
                                sample.data.icm20948.accel_raw[2],
                                sample.data.icm20948.gyro_raw[0],
                                sample.data.icm20948.gyro_raw[1],
                                sample.data.icm20948.gyro_raw[2],
                                sample.data.icm20948.temperature_raw,
                                sample.data.icm20948.mag_raw[0],
                                sample.data.icm20948.mag_raw[1],
                                sample.data.icm20948.mag_raw[2],
                                sample.data.icm20948.mag_valid ? 1u : 0u);
                sensor_log_csv_line(SD_LOG_STREAM_ICM20948, csvLine);
                break;

            case SENSOR_ID_SAM_M8Q:
                (void) snprintf(line,
                                sizeof(line),
                                "[SAM-M8Q] fix=%u sats=%u lat=%.6f lon=%.6f alt=%.2fm spd=%.2fm/s cog=%.2f hdop=%.2f tick=%lu\r\n",
                                sample.data.sam_m8q.fix_type,
                                sample.data.sam_m8q.satellites,
                                sample.data.sam_m8q.latitude_deg,
                                sample.data.sam_m8q.longitude_deg,
                                sample.data.sam_m8q.altitude_m,
                                sample.data.sam_m8q.speed_mps,
                                sample.data.sam_m8q.course_deg,
                                sample.data.sam_m8q.hdop,
                                (unsigned long) sample.tick_ms);
                sensor_log_sample_line(line);

                (void) snprintf(csvLine,
                                sizeof(csvLine),
                                "%lu,%u,%u,%u,%.8f,%.8f,%.4f,%.4f,%.4f,%.4f\r\n",
                                (unsigned long) sample.tick_ms,
                                sample.data.sam_m8q.valid_fix ? 1u : 0u,
                                sample.data.sam_m8q.fix_type,
                                sample.data.sam_m8q.satellites,
                                sample.data.sam_m8q.latitude_deg,
                                sample.data.sam_m8q.longitude_deg,
                                sample.data.sam_m8q.altitude_m,
                                sample.data.sam_m8q.speed_mps,
                                sample.data.sam_m8q.course_deg,
                                sample.data.sam_m8q.hdop);
                sensor_log_csv_line(SD_LOG_STREAM_SAM_M8Q, csvLine);
                break;

            default:
                break;
        }
    }
}

bool sensor_tasks_start(void)
{
    TaskHandle_t tmpHandle;
    TaskHandle_t bmpHandle;
    TaskHandle_t icmHandle;
    TaskHandle_t gnssHandle;
    TaskHandle_t logHandle;

    if (!platform_i2c0_init())
    {
        sensor_log("I2C0 init failed\r\n");
        return false;
    }

    if (!platform_sensor_irq_init())
    {
        sensor_log("Sensor IRQ init failed\r\n");
        return false;
    }

    g_sdLogAvailable = sd_log_init();
    if (g_sdLogAvailable)
    {
        sensor_log("SD log init ok\r\n");
    }
    else
    {
        char sdLine[160];
        const char* sdError = sd_log_last_error();
        unsigned long sdCode = (unsigned long) sd_log_last_code();

        (void) snprintf(sdLine,
                        sizeof(sdLine),
                        "SD log init failed (%s, code=%lu), halting startup\r\n",
                        (sdError != NULL) ? sdError : "unknown",
                        sdCode);
        sensor_log(sdLine);
        return false;
    }

    g_sensorQueue =
        xQueueCreateStatic(SENSOR_QUEUE_LENGTH, sizeof(sensor_sample_t), g_sensorQueueStorage, &g_sensorQueueControlBlock);
    if (g_sensorQueue == NULL)
    {
        sensor_log("Sensor queue create failed\r\n");
        return false;
    }

    ekf_fusion_init();

    tmpHandle = xTaskCreateStatic(tmp102_task,
                                  "tmp102",
                                  TASK_STACK_SMALL_WORDS,
                                  NULL,
                                  tskIDLE_PRIORITY + 1,
                                  g_tmpTaskStack,
                                  &g_tmpTaskTcb);

    bmpHandle = xTaskCreateStatic(bmp384_task,
                                  "bmp384",
                                  TASK_STACK_SMALL_WORDS,
                                  NULL,
                                  tskIDLE_PRIORITY + 1,
                                  g_bmpTaskStack,
                                  &g_bmpTaskTcb);

    icmHandle = xTaskCreateStatic(icm20948_task,
                                  "icm20948",
                                  TASK_STACK_MED_WORDS,
                                  NULL,
                                  tskIDLE_PRIORITY + 2,
                                  g_icmTaskStack,
                                  &g_icmTaskTcb);

    gnssHandle = xTaskCreateStatic(sam_m8q_task,
                                   "sam_m8q",
                                   TASK_STACK_MED_WORDS,
                                   NULL,
                                   tskIDLE_PRIORITY + 1,
                                   g_gnssTaskStack,
                                   &g_gnssTaskTcb);

    logHandle = xTaskCreateStatic(sensor_log_task,
                                  "sensor_log",
                                  TASK_STACK_LOG_WORDS,
                                  NULL,
                                  tskIDLE_PRIORITY + 1,
                                  g_logTaskStack,
                                  &g_logTaskTcb);

    if ((tmpHandle == NULL) || (bmpHandle == NULL) || (icmHandle == NULL) || (gnssHandle == NULL) || (logHandle == NULL))
    {
        sensor_log("Sensor task create failed\r\n");
        return false;
    }

    sensor_log("Sensor tasks started\r\n");
    return true;
}

#else

bool sensor_tasks_start(void)
{
    return false;
}

#endif
