/*
 * Qualcomm protected memory (PIMEM)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_PIMEM_H
#define HW_MISC_QCOM_PIMEM_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_PIMEM "qcom-pimem"
OBJECT_DECLARE_SIMPLE_TYPE(QcomPimemState, QCOM_PIMEM)

#define PIMEM_REGS_SIZE     0x2000
#define PIMEM_WINDOW_SIZE   0x4000000
#define PIMEM_NUM_WINDOWS   4

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: registers
 *  + sysbus MMIO region 1: the protected memory
 *  + QOM link "dram": memory behind it, "dram-base": its physical address
 */
struct QcomPimemState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion container;
    MemoryRegion window[PIMEM_NUM_WINDOWS];
    MemoryRegion *dram;
    uint64_t dram_base;

    uint32_t regs[PIMEM_REGS_SIZE / 4];
};

#endif
