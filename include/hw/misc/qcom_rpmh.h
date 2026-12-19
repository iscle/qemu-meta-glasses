/*
 * Qualcomm RPMh shared resources
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_QCOM_RPMH_H
#define HW_MISC_QCOM_RPMH_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_RPMH "qcom-rpmh"
OBJECT_DECLARE_SIMPLE_TYPE(QcomRpmhState, QCOM_RPMH)

#define VRM_NUM_REGS    (0x10000 / 4)
#define BCM_NUM_REGS    (0x11000 / 4)
#define BCM_NUM_IRQS    7
#define ARC_NUM_REGS    (0x14000 / 4)

/*
 * QEMU interface:
 *  + sysbus MMIO region 0: registers of the voltage regulator manager (VRM)
 *  + sysbus MMIO region 1: registers of the bus clock manager (BCM)
 *  + sysbus MMIO region 2: registers of the aggregated resource controller
 *    (ARC)
 *  + sysbus IRQs 0-6: interrupts of the BCM
 */
struct QcomRpmhState {
    SysBusDevice parent_obj;

    MemoryRegion vrm_iomem;
    uint32_t vrm[VRM_NUM_REGS];

    MemoryRegion bcm_iomem;
    qemu_irq bcm_irq[BCM_NUM_IRQS];
    uint32_t bcm[BCM_NUM_REGS];
    /* The sequencer of the BCM */
    uint64_t seq_out;
    uint8_t seq_imm;

    MemoryRegion arc_iomem;
    uint32_t arc[ARC_NUM_REGS];
};

#endif
