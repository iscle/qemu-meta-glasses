/*
 * Qualcomm PCI Express root complex
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_PCI_HOST_QCOM_PCIE_H
#define HW_PCI_HOST_QCOM_PCIE_H

#include "hw/pci/pci_bridge.h"
#include "hw/pci/pcie_host.h"
#include "qom/object.h"

#define TYPE_QCOM_PCIE "qcom-pcie"
OBJECT_DECLARE_SIMPLE_TYPE(QcomPcieState, QCOM_PCIE)

#define TYPE_QCOM_PCIE_ROOT "qcom-pcie-root"
OBJECT_DECLARE_SIMPLE_TYPE(QcomPcieRoot, QCOM_PCIE_ROOT)

struct QcomPcieRoot {
    PCIBridge parent_obj;
};

/*
 * QEMU interface:
 *  + Property "dma": what devices on the bus access
 *  + Property "config-base": address of the window for configuration accesses
 *  + sysbus MMIO region 0: PARF, the wrapper of the controller
 *  + sysbus MMIO region 1: PHY
 *  + sysbus MMIO region 2: the controller: configuration space of the root
 *    port (DBI), ELBI, and address translation (iATU)
 *  + sysbus MMIO region 3: window for configuration accesses
 *  + sysbus MMIO region 4: the memory space of the bus
 *  + sysbus IRQ 0: global interrupt
 *  + sysbus IRQs 1 to 4: INTA to INTD
 *  + Unnamed GPIO input 0: PERST#, the reset of the device on the bus
 *  + Unnamed GPIO input 1: that device has power
 */
struct QcomPcieState {
    PCIHostState parent_obj;

    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    uint64_t config_base;

    MemoryRegion parf, phy, core, config, mem, no_device, io;
    qemu_irq irq;
    qemu_irq intx[PCI_NUM_PINS];
    QcomPcieRoot root;

    bool perst_n;
    bool powered;
    bool link_up;
    uint32_t parf_regs[0x3000 / 4];
    uint32_t phy_regs[0x2000 / 4];
    uint32_t elbi_regs[0xe0 / 4];
    uint32_t iatu_regs[0x1000 / 4];
};

#endif
