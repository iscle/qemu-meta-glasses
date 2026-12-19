/*
 * Qualcomm always-on processor (AOP)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_QCOM_AOP_H
#define HW_MISC_QCOM_AOP_H

#include "hw/arm/armv7m.h"
#include "hw/core/sysbus.h"
#include "hw/cpu/cluster.h"
#include "qom/object.h"

#define TYPE_QCOM_AOP "qcom-aop"
OBJECT_DECLARE_SIMPLE_TYPE(QcomAopState, QCOM_AOP)

#define QCOM_AOP_NUM_WINDOWS 4
/* The firmware stops if the interrupt controller has more */
#define QCOM_AOP_NUM_IRQS    128

/*
 * QEMU interface:
 *  + QOM property "memory": system memory of the SoC
 *  + QOM property "cluster-id": number of the CPU cluster of the core
 *  + Clock input "clk": clock of the core
 *  + unnamed GPIO inputs: interrupts of the core
 *  + named GPIO input "release": take the core out of reset when high
 */
struct QcomAopState {
    SysBusDevice parent_obj;

    CPUClusterState cluster;
    ARMv7MState armv7m;
    MemoryRegion view;
    MemoryRegion window[QCOM_AOP_NUM_WINDOWS];
    Clock *clk;

    MemoryRegion *memory;
    uint32_t cluster_id;
    bool released;
};

#endif
