#include "sensors/sam_m8q_sensor.h"

#include <ctype.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "platform_uart.h"

#define SAM_M8Q_LINE_MAX  128u

typedef struct sam_m8q_ctx_s
{
    bool initialized;
    char line[SAM_M8Q_LINE_MAX];
    uint32_t lineIndex;
    sam_m8q_sample_t latest;
} sam_m8q_ctx_t;

static sam_m8q_ctx_t g_gnss = {0};

static bool gnss_is_hex(char c)
{
    return (bool) isxdigit((unsigned char) c);
}

static uint8_t gnss_hex_value(char c)
{
    if ((c >= '0') && (c <= '9'))
    {
        return (uint8_t) (c - '0');
    }
    c = (char) toupper((unsigned char) c);
    return (uint8_t) (10 + (c - 'A'));
}

static bool gnss_validate_checksum(const char* sentence)
{
    uint8_t checksum = 0;
    const char* ptr;
    const char* star = strchr(sentence, '*');

    if ((sentence == NULL) || (sentence[0] != '$') || (star == NULL))
    {
        return false;
    }

    if (strlen(star) < 3u)
    {
        return false;
    }

    if ((!gnss_is_hex(star[1])) || (!gnss_is_hex(star[2])))
    {
        return false;
    }

    for (ptr = sentence + 1; ptr < star; ++ptr)
    {
        checksum ^= (uint8_t) *ptr;
    }

    return checksum == (uint8_t) ((gnss_hex_value(star[1]) << 4) | gnss_hex_value(star[2]));
}

static bool gnss_parse_coord(const char* field, const char* hemi, bool isLat, float* outDeg)
{
    (void) isLat;
    char* end = NULL;
    double raw;
    double deg;
    double minutes;
    double dec;

    if ((field == NULL) || (hemi == NULL) || (outDeg == NULL) || (field[0] == '\0') || (hemi[0] == '\0'))
    {
        return false;
    }

    raw = strtod(field, &end);
    if (end == field)
    {
        return false;
    }

    if (isLat)
    {
        deg = (double) ((int) (raw / 100.0));
    }
    else
    {
        deg = (double) ((int) (raw / 100.0));
    }

    minutes = raw - (deg * 100.0);
    dec = deg + (minutes / 60.0);

    if ((hemi[0] == 'S') || (hemi[0] == 'W'))
    {
        dec = -dec;
    }

    *outDeg = (float) dec;
    return true;
}

static uint32_t gnss_split_fields(char* sentence, char* fields[], uint32_t maxFields)
{
    uint32_t count = 0;
    char* token = sentence;

    while ((token != NULL) && (count < maxFields))
    {
        char* comma = strchr(token, ',');
        if (comma != NULL)
        {
            *comma = '\0';
            fields[count++] = token;
            token = comma + 1;
            continue;
        }

        fields[count++] = token;
        token = NULL;
    }

    return count;
}

static bool gnss_parse_gga(char* payload, sam_m8q_sample_t* sample)
{
    char* fields[16] = {0};
    uint32_t numFields = gnss_split_fields(payload, fields, 16u);

    if (numFields < 10u)
    {
        return false;
    }

    (void) gnss_parse_coord(fields[2], fields[3], true, &sample->latitude_deg);
    (void) gnss_parse_coord(fields[4], fields[5], false, &sample->longitude_deg);

    sample->fix_type = (uint8_t) strtoul(fields[6], NULL, 10);
    sample->satellites = (uint8_t) strtoul(fields[7], NULL, 10);
    sample->hdop = strtof(fields[8], NULL);
    sample->altitude_m = strtof(fields[9], NULL);
    sample->valid_fix = (sample->fix_type > 0u);

    return true;
}

static bool gnss_parse_rmc(char* payload, sam_m8q_sample_t* sample)
{
    char* fields[16] = {0};
    uint32_t numFields = gnss_split_fields(payload, fields, 16u);
    float speedKnots;

    if (numFields < 9u)
    {
        return false;
    }

    sample->valid_fix = (fields[2][0] == 'A');

    (void) gnss_parse_coord(fields[3], fields[4], true, &sample->latitude_deg);
    (void) gnss_parse_coord(fields[5], fields[6], false, &sample->longitude_deg);

    speedKnots = strtof(fields[7], NULL);
    sample->speed_mps = speedKnots * 0.514444f;
    sample->course_deg = strtof(fields[8], NULL);

    return true;
}

static bool gnss_parse_sentence(char* sentence)
{
    char local[SAM_M8Q_LINE_MAX];
    char* star;
    char* payload;

    if ((sentence == NULL) || (!gnss_validate_checksum(sentence)))
    {
        return false;
    }

    strncpy(local, sentence, sizeof(local) - 1u);
    local[sizeof(local) - 1u] = '\0';

    star = strchr(local, '*');
    if (star == NULL)
    {
        return false;
    }
    *star = '\0';

    payload = local + 1;

    if ((strncmp(payload, "GPGGA", 5u) == 0) || (strncmp(payload, "GNGGA", 5u) == 0))
    {
        return gnss_parse_gga(payload, &g_gnss.latest);
    }

    if ((strncmp(payload, "GPRMC", 5u) == 0) || (strncmp(payload, "GNRMC", 5u) == 0))
    {
        return gnss_parse_rmc(payload, &g_gnss.latest);
    }

    return false;
}

bool sam_m8q_sensor_init(unsigned int baudrate)
{
    memset(&g_gnss, 0, sizeof(g_gnss));
    g_gnss.initialized = platform_uart1_init((uint32_t) baudrate);
    return g_gnss.initialized;
}

bool sam_m8q_sensor_poll(sam_m8q_sample_t* sample, bool* updated)
{
    uint8_t byte = 0;

    if ((sample == NULL) || (updated == NULL) || (!g_gnss.initialized))
    {
        return false;
    }

    *updated = false;

    while (platform_uart1_read_byte(&byte))
    {
        if (byte == '\r')
        {
            continue;
        }

        if (byte == '\n')
        {
            g_gnss.line[g_gnss.lineIndex] = '\0';
            if (g_gnss.lineIndex > 0u)
            {
                if (gnss_parse_sentence(g_gnss.line))
                {
                    *updated = true;
                }
            }
            g_gnss.lineIndex = 0u;
            continue;
        }

        if (g_gnss.lineIndex < (SAM_M8Q_LINE_MAX - 1u))
        {
            g_gnss.line[g_gnss.lineIndex++] = (char) byte;
        }
        else
        {
            g_gnss.lineIndex = 0u;
        }
    }

    *sample = g_gnss.latest;
    return true;
}

