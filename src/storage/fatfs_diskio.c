#if (defined(TARGET_TM4C123) || defined(PART_TM4C123GH6PM)) && (!defined(HW_USE_FATFS) || (HW_USE_FATFS != 0))

#include "diskio.h"

#include "storage/sd_card.h"

#define DEV_MMC  0u

static volatile DSTATUS g_status = STA_NOINIT;

DSTATUS disk_initialize(BYTE pdrv)
{
    if (pdrv != DEV_MMC)
    {
        return STA_NOINIT;
    }

    if (sd_card_init())
    {
        g_status = 0u;
    }
    else
    {
        g_status = STA_NOINIT;
    }

    return g_status;
}

DSTATUS disk_status(BYTE pdrv)
{
    if (pdrv != DEV_MMC)
    {
        return STA_NOINIT;
    }

    if (sd_card_is_initialized())
    {
        g_status = 0u;
    }
    else
    {
        g_status = STA_NOINIT;
    }

    return g_status;
}

DRESULT disk_read(BYTE pdrv, BYTE* buff, LBA_t sector, UINT count)
{
    UINT i;

    if ((pdrv != DEV_MMC) || (buff == 0) || (count == 0u))
    {
        return RES_PARERR;
    }

    if ((disk_status(pdrv) & STA_NOINIT) != 0u)
    {
        return RES_NOTRDY;
    }

    for (i = 0u; i < count; ++i)
    {
        if (!sd_card_read_block((uint32_t) sector + i, &buff[i * 512u]))
        {
            return RES_ERROR;
        }
    }

    return RES_OK;
}

#if FF_FS_READONLY == 0
DRESULT disk_write(BYTE pdrv, const BYTE* buff, LBA_t sector, UINT count)
{
    UINT i;

    if ((pdrv != DEV_MMC) || (buff == 0) || (count == 0u))
    {
        return RES_PARERR;
    }

    if ((disk_status(pdrv) & STA_NOINIT) != 0u)
    {
        return RES_NOTRDY;
    }

    for (i = 0u; i < count; ++i)
    {
        if (!sd_card_write_block((uint32_t) sector + i, &buff[i * 512u]))
        {
            return RES_ERROR;
        }
    }

    return RES_OK;
}
#endif

DRESULT disk_ioctl(BYTE pdrv, BYTE cmd, void* buff)
{
    if (pdrv != DEV_MMC)
    {
        return RES_PARERR;
    }

    if ((disk_status(pdrv) & STA_NOINIT) != 0u)
    {
        return RES_NOTRDY;
    }

    switch (cmd)
    {
        case CTRL_SYNC:
            return RES_OK;

        case GET_SECTOR_SIZE:
            if (buff != 0)
            {
                *(WORD*) buff = 512u;
                return RES_OK;
            }
            return RES_PARERR;

        default:
            return RES_PARERR;
    }
}

DWORD get_fattime(void)
{
    /* 2026-01-01 00:00:00 */
    return (DWORD) (((2026u - 1980u) << 25) | (1u << 21) | (1u << 16));
}

#endif
