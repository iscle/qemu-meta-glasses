/*
 * Qualcomm shared memory (SMEM), for models of processors which use it
 *
 * The boot loader divides the memory into partitions, one for each pair of
 * processors. Both allocate numbered items in it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "hw/misc/qcom_smem.h"
#include "system/address-spaces.h"
#include "system/dma.h"

#define TOC_SIZE                (4 * KiB)       /* at the end */
#define TOC_MAGIC               0x434f5424      /* "$TOC" */
#define TOC_NUM_ENTRIES         8
#define TOC_ENTRIES             0x20
#define TOC_ENTRY_SIZE          0x30
#define TOC_MAX_ENTRIES         ((TOC_SIZE - TOC_ENTRIES) / TOC_ENTRY_SIZE)
#define PART_MAGIC              0x54525024      /* "$PRT" */
#define PART_SIZE               8
#define PART_FREE               12      /* items grow up to here ... */
#define PART_FREE_CACHED        16      /* ... and down to here */
#define PART_ITEMS              0x20
#define ITEM_CANARY             0xa5a5
#define ITEM_HEADER             16

uint32_t qcom_smem_ldl(uint32_t addr)
{
    return ldl_le_phys(&address_space_memory, addr);
}

uint16_t qcom_smem_lduw(uint32_t addr)
{
    return lduw_le_phys(&address_space_memory, addr);
}

void qcom_smem_stl(uint32_t addr, uint32_t value)
{
    stl_le_phys(&address_space_memory, addr, value);
}

bool qcom_smem_is_valid(const QcomSmem *s)
{
    return s->size >= TOC_SIZE;
}

/* The partition shared with the application processors, or 0 */
static uint32_t smem_partition(const QcomSmem *s)
{
    uint32_t toc = s->base + s->size - TOC_SIZE;
    uint32_t num = qcom_smem_ldl(toc + TOC_NUM_ENTRIES);

    if (qcom_smem_ldl(toc) != TOC_MAGIC || num > TOC_MAX_ENTRIES) {
        return 0;
    }
    for (uint32_t i = 0; i < num; i++) {
        uint32_t entry = toc + TOC_ENTRIES + i * TOC_ENTRY_SIZE;
        uint32_t offset = qcom_smem_ldl(entry);
        uint32_t size = qcom_smem_ldl(entry + 4);
        uint32_t hosts = qcom_smem_ldl(entry + 12);

        if (hosts != (QCOM_SMEM_HOST_APSS | s->host << 16) &&
            hosts != (s->host | QCOM_SMEM_HOST_APSS << 16)) {
            continue;
        }
        if (size > s->size || offset > s->size - size ||
            qcom_smem_ldl(s->base + offset) != PART_MAGIC ||
            qcom_smem_ldl(s->base + offset + PART_SIZE) != size) {
            return 0;
        }
        return s->base + offset;
    }
    return 0;
}

static uint32_t smem_item(const QcomSmem *s, unsigned item, uint32_t *size,
                          bool create)
{
    uint32_t part = smem_partition(s), free, limit, offset, data;
    uint32_t aligned = ROUND_UP(*size, 8);

    if (!part) {
        return 0;
    }
    free = qcom_smem_ldl(part + PART_FREE);
    limit = qcom_smem_ldl(part + PART_FREE_CACHED);
    if (limit > qcom_smem_ldl(part + PART_SIZE) || free > limit) {
        return 0;
    }
    for (offset = PART_ITEMS; offset < free; ) {
        uint32_t header = part + offset;
        uint32_t len = qcom_smem_ldl(header + 4);
        uint16_t data_padding = qcom_smem_lduw(header + 8);
        uint16_t header_padding = qcom_smem_lduw(header + 10);

        if (qcom_smem_lduw(header) != ITEM_CANARY || len > free ||
            data_padding > len ||
            ITEM_HEADER + header_padding + len > free - offset) {
            return 0;
        }
        if (qcom_smem_lduw(header + 2) == item) {
            if (len - data_padding < *size) {
                return 0;
            }
            *size = len - data_padding;
            return header + ITEM_HEADER + header_padding;
        }
        offset += ITEM_HEADER + header_padding + len;
    }
    if (!create || ITEM_HEADER + aligned > limit - free) {
        return 0;
    }

    data = part + free + ITEM_HEADER;
    qcom_smem_stl(part + free, ITEM_CANARY | item << 16);
    qcom_smem_stl(part + free + 4, aligned);
    qcom_smem_stl(part + free + 8, aligned - *size);
    qcom_smem_stl(part + free + 12, 0);
    address_space_set(&address_space_memory, data, 0, aligned,
                      MEMTXATTRS_UNSPECIFIED);
    /* Others find the item once the end of the list moves */
    smp_wmb();
    qcom_smem_stl(part + PART_FREE, free + ITEM_HEADER + aligned);
    return data;
}

uint32_t qcom_smem_get(const QcomSmem *s, unsigned item, uint32_t *size)
{
    return smem_item(s, item, size, false);
}

uint32_t qcom_smem_alloc(const QcomSmem *s, unsigned item, uint32_t size)
{
    return smem_item(s, item, &size, true);
}
