#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "portable.h"
#include "task.h"

#if (configSUPPORT_DYNAMIC_ALLOCATION == 0)
    #error "configSUPPORT_DYNAMIC_ALLOCATION must be set to 1 when using freertos_heap.c"
#endif

typedef struct A_BLOCK_LINK
{
    struct A_BLOCK_LINK* pxNextFreeBlock;
    size_t xBlockSize;
} BlockLink_t;

static uint8_t ucHeap[configTOTAL_HEAP_SIZE];

static BlockLink_t xStart;
static BlockLink_t* pxEnd = NULL;

static const size_t xHeapStructSize = (sizeof(BlockLink_t) + (size_t) (portBYTE_ALIGNMENT - 1)) &
                                      ~((size_t) portBYTE_ALIGNMENT_MASK);

#define heapMINIMUM_BLOCK_SIZE ((size_t) (xHeapStructSize * 2))

static size_t xFreeBytesRemaining = 0u;
static size_t xMinimumEverFreeBytesRemaining = 0u;
static size_t xBlockAllocatedBit = 0u;

static void prvInsertBlockIntoFreeList(BlockLink_t* pxBlockToInsert);
static void prvHeapInit(void);

void* pvPortMalloc(size_t xWantedSize)
{
    BlockLink_t* pxBlock;
    BlockLink_t* pxPreviousBlock;
    BlockLink_t* pxNewBlock;
    void* pvReturn = NULL;

    vTaskSuspendAll();
    {
        if (pxEnd == NULL)
        {
            prvHeapInit();
        }

        if (xWantedSize > 0u)
        {
            xWantedSize += xHeapStructSize;

            if ((xWantedSize & portBYTE_ALIGNMENT_MASK) != 0u)
            {
                xWantedSize += (portBYTE_ALIGNMENT - (xWantedSize & portBYTE_ALIGNMENT_MASK));
            }
        }

        if ((xWantedSize > 0u) && (xWantedSize < xFreeBytesRemaining))
        {
            pxPreviousBlock = &xStart;
            pxBlock = xStart.pxNextFreeBlock;

            while ((pxBlock->xBlockSize < xWantedSize) && (pxBlock->pxNextFreeBlock != NULL))
            {
                pxPreviousBlock = pxBlock;
                pxBlock = pxBlock->pxNextFreeBlock;
            }

            if (pxBlock != pxEnd)
            {
                pvReturn = (void*) (((uint8_t*) pxBlock) + xHeapStructSize);
                pxPreviousBlock->pxNextFreeBlock = pxBlock->pxNextFreeBlock;

                if ((pxBlock->xBlockSize - xWantedSize) > heapMINIMUM_BLOCK_SIZE)
                {
                    pxNewBlock = (BlockLink_t*) (((uint8_t*) pxBlock) + xWantedSize);
                    pxNewBlock->xBlockSize = pxBlock->xBlockSize - xWantedSize;
                    pxBlock->xBlockSize = xWantedSize;
                    prvInsertBlockIntoFreeList(pxNewBlock);
                }

                xFreeBytesRemaining -= pxBlock->xBlockSize;

                if (xFreeBytesRemaining < xMinimumEverFreeBytesRemaining)
                {
                    xMinimumEverFreeBytesRemaining = xFreeBytesRemaining;
                }

                pxBlock->xBlockSize |= xBlockAllocatedBit;
                pxBlock->pxNextFreeBlock = NULL;
            }
        }
    }
    (void) xTaskResumeAll();

    return pvReturn;
}

void vPortFree(void* pv)
{
    uint8_t* puc;
    BlockLink_t* pxLink;

    if (pv == NULL)
    {
        return;
    }

    puc = (uint8_t*) pv;
    puc -= xHeapStructSize;
    pxLink = (BlockLink_t*) puc;

    configASSERT((pxLink->xBlockSize & xBlockAllocatedBit) != 0u);
    configASSERT(pxLink->pxNextFreeBlock == NULL);

    if ((pxLink->xBlockSize & xBlockAllocatedBit) != 0u)
    {
        if (pxLink->pxNextFreeBlock == NULL)
        {
            pxLink->xBlockSize &= ~xBlockAllocatedBit;

            vTaskSuspendAll();
            {
                xFreeBytesRemaining += pxLink->xBlockSize;
                prvInsertBlockIntoFreeList(pxLink);
            }
            (void) xTaskResumeAll();
        }
    }
}

void vPortInitialiseBlocks(void)
{
    pxEnd = NULL;
    xFreeBytesRemaining = 0u;
    xMinimumEverFreeBytesRemaining = 0u;
    xStart.pxNextFreeBlock = NULL;
    xStart.xBlockSize = 0u;
}

void vPortDefineHeapRegions(const HeapRegion_t* const pxHeapRegions)
{
    (void) pxHeapRegions;
}

size_t xPortGetFreeHeapSize(void)
{
    return xFreeBytesRemaining;
}

size_t xPortGetMinimumEverFreeHeapSize(void)
{
    return xMinimumEverFreeBytesRemaining;
}

static void prvHeapInit(void)
{
    BlockLink_t* pxFirstFreeBlock;
    uint8_t* pucAlignedHeap;
    size_t xAddress;
    size_t xTotalHeapSize;

    xTotalHeapSize = configTOTAL_HEAP_SIZE;
    xAddress = (size_t) ucHeap;

    if ((xAddress & portBYTE_ALIGNMENT_MASK) != 0u)
    {
        xAddress += (portBYTE_ALIGNMENT - 1u);
        xAddress &= ~((size_t) portBYTE_ALIGNMENT_MASK);
        xTotalHeapSize -= (size_t) (xAddress - (size_t) ucHeap);
    }

    pucAlignedHeap = (uint8_t*) xAddress;

    xStart.xBlockSize = 0u;
    xStart.pxNextFreeBlock = (BlockLink_t*) pucAlignedHeap;

    xAddress = ((size_t) pucAlignedHeap) + xTotalHeapSize;
    xAddress -= xHeapStructSize;
    xAddress &= ~((size_t) portBYTE_ALIGNMENT_MASK);
    pxEnd = (BlockLink_t*) xAddress;
    pxEnd->xBlockSize = 0u;
    pxEnd->pxNextFreeBlock = NULL;

    pxFirstFreeBlock = (BlockLink_t*) pucAlignedHeap;
    pxFirstFreeBlock->xBlockSize = (size_t) (((uint8_t*) pxEnd) - ((uint8_t*) pxFirstFreeBlock));
    pxFirstFreeBlock->pxNextFreeBlock = pxEnd;

    xBlockAllocatedBit = ((size_t) 1u) << ((sizeof(size_t) * 8u) - 1u);

    configASSERT((xBlockAllocatedBit & pxFirstFreeBlock->xBlockSize) == 0u);

    xFreeBytesRemaining = pxFirstFreeBlock->xBlockSize;
    xMinimumEverFreeBytesRemaining = xFreeBytesRemaining;
}

static void prvInsertBlockIntoFreeList(BlockLink_t* pxBlockToInsert)
{
    uint8_t* puc;
    BlockLink_t* pxIterator;

    for (pxIterator = &xStart;
         (pxIterator->pxNextFreeBlock < pxBlockToInsert) && (pxIterator->pxNextFreeBlock != NULL);
         pxIterator = pxIterator->pxNextFreeBlock)
    {
    }

    puc = (uint8_t*) pxIterator;

    if ((puc + pxIterator->xBlockSize) == (uint8_t*) pxBlockToInsert)
    {
        pxIterator->xBlockSize += pxBlockToInsert->xBlockSize;
        pxBlockToInsert = pxIterator;
    }

    puc = (uint8_t*) pxBlockToInsert;

    if ((puc + pxBlockToInsert->xBlockSize) == (uint8_t*) pxIterator->pxNextFreeBlock)
    {
        if (pxIterator->pxNextFreeBlock != pxEnd)
        {
            pxBlockToInsert->xBlockSize += pxIterator->pxNextFreeBlock->xBlockSize;
            pxBlockToInsert->pxNextFreeBlock = pxIterator->pxNextFreeBlock->pxNextFreeBlock;
        }
        else
        {
            pxBlockToInsert->pxNextFreeBlock = pxEnd;
        }
    }
    else
    {
        pxBlockToInsert->pxNextFreeBlock = pxIterator->pxNextFreeBlock;
    }

    if (pxIterator != pxBlockToInsert)
    {
        pxIterator->pxNextFreeBlock = pxBlockToInsert;
    }
}
