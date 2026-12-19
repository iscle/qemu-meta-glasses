/*
 * Arm MMU-500 (SMMUv2) as integrated in Qualcomm SoCs
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_QCOM_SMMU500_H
#define HW_ARM_QCOM_SMMU500_H

#include "hw/arm/smmu-common.h"
#include "qom/object.h"

#define TYPE_QCOM_SMMU500 "qcom-smmu500"
OBJECT_DECLARE_TYPE(QcomSmmu500State, QcomSmmu500Class, QCOM_SMMU500)

struct QcomSmmu500Class {
    SMMUBaseClass parent_class;

    DeviceRealize parent_realize;
};

#define TYPE_QCOM_SMMU500_MEMORY_REGION "qcom-smmu500-memory-region"

#define QCOM_SMMU500_MAX_CBS    128

/*
 * QEMU interface:
 *  + QOM property "memory": the address space behind the SMMU
 *  + QOM property "contexts": number of context banks and of their interrupts
 *  + QOM property "stream-groups": number of stream mapping register groups
 *  + QOM property "page-bits": log2 of the pages of the global register
 *    space; the context banks follow it
 *  + sysbus MMIO region 0: the registers
 *  + sysbus IRQ 0: global fault of the non-secure side
 *  + sysbus IRQs 1..contexts: context interrupts
 *  + qcom_smmu500_master(): what a bus master has to use as its memory
 */
struct QcomSmmu500State {
    SMMUState parent_obj;

    MemoryRegion iomem;
    qemu_irq irq;
    qemu_irq cb_irq[QCOM_SMMU500_MAX_CBS];

    uint8_t contexts;
    uint8_t stream_groups;
    uint8_t page_bits;

    uint32_t num_regs;
    uint32_t *regs;
    GPtrArray *masters;
};

/**
 * qcom_smmu500_master: connect a bus master
 * @s: the SMMU, which must be realized
 * @name: name of the bus master
 * @sid: its stream ID
 *
 * Returns: the memory region that the bus master sees.
 */
MemoryRegion *qcom_smmu500_master(QcomSmmu500State *s, const char *name,
                                  uint16_t sid);

#endif
