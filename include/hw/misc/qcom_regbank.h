/*
 * Qualcomm register bank: storage for register blocks without behaviour
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_REGBANK_H
#define HW_MISC_QCOM_REGBANK_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_REGBANK "qcom-regbank"
OBJECT_DECLARE_SIMPLE_TYPE(QcomRegBankState, QCOM_REGBANK)

typedef struct QcomRegReset {
    uint32_t offset;
    uint32_t value;
} QcomRegReset;

struct QcomRegBankState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    GHashTable *regs;           /* word offset -> value */

    char *name;
    uint64_t size;
    const QcomRegReset *reset;  /* non-zero reset values */
    size_t num_reset;

    /* collapse polling loops in the log */
    uint64_t last_key;
    uint64_t repeat;
};

DeviceState *qcom_regbank_create(Object *parent, const char *name,
                                 hwaddr base, uint64_t size, int priority,
                                 const QcomRegReset *reset, size_t num_reset);

#endif
