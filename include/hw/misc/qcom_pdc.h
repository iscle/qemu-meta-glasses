/*
 * Qualcomm power domain controller (PDC)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_QCOM_PDC_H
#define HW_MISC_QCOM_PDC_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_PDC "qcom-pdc"
OBJECT_DECLARE_SIMPLE_TYPE(QcomPdcState, QCOM_PDC)

#define PDC_MAX_DRVS    32
#define PDC_MAX_PINS    256
#define PDC_DRV_SIZE    0x10000
#define PDC_NUM_REGS    (PDC_DRV_SIZE / 4)

typedef struct QcomPdcDrv {
    QcomPdcState *pdc;
    MemoryRegion iomem;
    uint32_t regs[PDC_NUM_REGS];
} QcomPdcDrv;

/*
 * QEMU interface:
 *  + QOM property "num-drvs": number of subsystems
 *  + QOM property "num-pins": number of interrupts
 *  + QOM property "irq-drv": the DRV with the polarity of the interrupts
 *  + QOM property "version": value of the identification register
 *  + QOM property "seq-words": size of the memory of the sequencers
 *  + sysbus MMIO region 0: registers, 64 KiB for each DRV
 *  + unnamed GPIO inputs: the interrupts
 *  + unnamed GPIO outputs: the interrupts, active high, for the GIC
 */
struct QcomPdcState {
    SysBusDevice parent_obj;

    uint32_t num_drvs;
    uint32_t num_pins;
    uint32_t irq_drv;
    uint32_t version;
    uint32_t seq_words;

    MemoryRegion container;
    QcomPdcDrv *drv;
    uint32_t level[PDC_MAX_PINS / 32];
    qemu_irq out[PDC_MAX_PINS];
};

#endif
