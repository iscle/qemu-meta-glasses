/*
 * Qualcomm GPI DMA controller (GSI) of a QUPv3 wrapper
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DMA_QCOM_GPI_H
#define HW_DMA_QCOM_GPI_H

#include "hw/char/qcom_geni_se.h"
#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_GPI "qcom-gpi"
OBJECT_DECLARE_SIMPLE_TYPE(QcomGpiState, QCOM_GPI)

#define QCOM_GPI_MMIO_SIZE      0x60000
#define QCOM_GPI_INTERFACES     12
#define QCOM_GPI_MAX_SE         8

/*
 * QEMU interface:
 *  + QOM property "dma": the memory that the controller sees
 *  + QOM properties "se[0]".."se[7]": the serial engines of the wrapper
 *  + sysbus MMIO region 0: registers
 *  + sysbus IRQs 0..11: one for each interface (GPII)
 */
struct QcomGpiState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion *dma;
    AddressSpace dma_as;
    QcomGeniSeState *se[QCOM_GPI_MAX_SE];
    qemu_irq irq[QCOM_GPI_INTERFACES];

    uint32_t regs[QCOM_GPI_MMIO_SIZE / 4];
};

#endif
