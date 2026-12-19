/*
 * Qualcomm CPUCP, the microcontroller that manages the application processors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_CPUCP_H
#define HW_MISC_QCOM_CPUCP_H

#include "hw/core/sysbus.h"
#include "hw/misc/rv32_core.h"
#include "qom/object.h"

#define TYPE_QCOM_CPUCP "qcom-cpucp"
OBJECT_DECLARE_SIMPLE_TYPE(QcomCpucpState, QCOM_CPUCP)

#define CPUCP_NUM_IRQS          32
#define CPUCP_TCM_SIZE          0x10000
#define CPUCP_CTRL_SIZE         0x1000
#define CPUCP_PRIVATE_SIZE      0x8000

/*
 * MMIO region 0: tightly coupled memory, 1: control, 2: doorbell
 * GPIO inputs: interrupts of the core
 */
struct QcomCpucpState {
    SysBusDevice parent_obj;

    /* Address space of the core */
    MemoryRegion container;
    AddressSpace as;
    MemoryRegion system_alias;
    MemoryRegion tcm_alias;
    MemoryRegion private;

    MemoryRegion tcm;
    MemoryRegion ctrl;
    MemoryRegion doorbell;

    RV32Core core;
    QEMUTimer *timer;           /* runs the core */
    bool running;

    uint32_t ctrl_regs[CPUCP_CTRL_SIZE / 4];
    uint32_t private_regs[CPUCP_PRIVATE_SIZE / 4];
    uint32_t irq_level;
    uint32_t irq_latched;
    uint32_t irq_active;        /* number + 1 of the one in service */
    uint32_t scratch[8];

    MemoryRegion *memory;
    uint32_t freq_hz;
};

#endif
