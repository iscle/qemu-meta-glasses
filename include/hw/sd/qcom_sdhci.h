/*
 * Qualcomm SD host controller (SDCC5 and later)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_SD_QCOM_SDHCI_H
#define HW_SD_QCOM_SDHCI_H

#include "hw/core/sysbus.h"
#include "hw/sd/cqhci.h"
#include "hw/sd/sdhci.h"
#include "qom/object.h"

#define TYPE_QCOM_SDHCI "qcom-sdhci"
OBJECT_DECLARE_SIMPLE_TYPE(QcomSdhciState, QCOM_SDHCI)

#define QCOM_SDHCI_SIZE         0x1000
#define QCOM_SDHCI_VENDOR       0x200
#define QCOM_SDHCI_VENDOR_SIZE  0x200

#define QCOM_SDHCI_CQE_VENDOR   0xa00
#define QCOM_SDHCI_CQE_VENDOR_SIZE 0x100

/*
 * sysbus MMIO region 0 is the register space of the controller, 1 the one of
 * the command queueing engine. Interrupt 0 is the one of the host controller,
 * 1 the power control interrupt. The property "crypto" is the inline crypto
 * engine, with the interface TYPE_CQHCI_CRYPTO_IF.
 */
struct QcomSdhciState {
    SysBusDevice parent_obj;

    MemoryRegion container;
    MemoryRegion hc;
    MemoryRegion vendor;
    SDHCIState sdhci;
    CQHCIState cqhci;
    MemoryRegion cqe_container;
    MemoryRegion cqe_vendor;
    qemu_irq irq;
    qemu_irq pwr_irq;
    bool hc_level;
    bool cqe_level;

    uint32_t cqe_regs[QCOM_SDHCI_CQE_VENDOR_SIZE / 4];
    uint32_t regs[QCOM_SDHCI_VENDOR_SIZE / 4];
};

#endif
