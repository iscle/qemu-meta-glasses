/*
 * Control of the cores in Qualcomm's application processor subsystem (APSS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_APSS_H
#define HW_MISC_QCOM_APSS_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

/*
 * Sysbus MMIO regions:
 *  0: registers for all cores
 *  1: registers of each core, 64 KiB each
 * Named GPIO inputs "power-down-request" (from each core) and "wake" (from its
 * redistributor)
 * Property "num-cpus": the number of cores, which are those with the lowest
 * indexes.
 */
#define TYPE_QCOM_APSS "qcom-apss"
OBJECT_DECLARE_SIMPLE_TYPE(QcomApssState, QCOM_APSS)

#define QCOM_APSS_MAX_CPUS      8
#define QCOM_APSS_SHARED_SIZE   0x1000
#define QCOM_APSS_CORE_SIZE     0x1000
#define QCOM_APSS_CORE_STRIDE   0x10000

typedef struct QcomApssCore {
    QcomApssState *apss;
    MemoryRegion iomem;
    uint32_t regs[QCOM_APSS_CORE_SIZE / 4];
    bool wake;
    bool down;
} QcomApssCore;

struct QcomApssState {
    SysBusDevice parent_obj;

    MemoryRegion shared;
    MemoryRegion cores;
    uint32_t regs[QCOM_APSS_SHARED_SIZE / 4];
    QcomApssCore core[QCOM_APSS_MAX_CPUS];
    uint32_t num_cpus;
    qemu_irq off;       /* high while no core has power */
};

#endif
