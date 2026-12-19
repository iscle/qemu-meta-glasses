/*
 * Qualcomm XPUv3 access protection unit
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_XPU_H
#define HW_MISC_QCOM_XPU_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_XPU "qcom-xpu"
OBJECT_DECLARE_SIMPLE_TYPE(QcomXpuState, QCOM_XPU)

typedef enum QcomXpuType {
    QCOM_XPU_MPU,       /* resource groups are address ranges */
    QCOM_XPU_APU,       /* resource groups are fixed register blocks */
} QcomXpuType;

struct QcomXpuState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t type;
    uint32_t groups;
    uint32_t words;
    uint32_t *regs;
};

DeviceState *qcom_xpu_create(Object *parent, hwaddr base, QcomXpuType type,
                             uint32_t groups);

#endif
