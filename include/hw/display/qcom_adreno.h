/*
 * Qualcomm Adreno 600 series GPU
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_QCOM_ADRENO_H
#define HW_DISPLAY_QCOM_ADRENO_H

#include "hw/arm/armv7m.h"
#include "hw/core/sysbus.h"
#include "hw/cpu/cluster.h"
#include "hw/misc/qcom_rpmh_rsc.h"
#include "qom/object.h"

#define TYPE_QCOM_ADRENO "qcom-adreno"
OBJECT_DECLARE_SIMPLE_TYPE(QcomAdrenoState, QCOM_ADRENO)

#define QCOM_ADRENO_SIZE        0xa0000
/* The clock controller of the GPU is in the middle of the registers */
#define QCOM_ADRENO_CC          0x90000
#define QCOM_ADRENO_CC_END      0x9a000
/* Adaptive clock distribution (ACD), a part of the clock controller */
#define QCOM_ADRENO_ACD         0x99800
#define QCOM_ADRENO_ACD_SIZE    0x100
#define QCOM_ADRENO_TCM_SIZE    0x4000
#define QCOM_ADRENO_NUM_IRQS    64
#define QCOM_ADRENO_NUM_TIMERS  4

typedef struct QcomAdrenoTimer {
    QcomAdrenoState *gpu;
    QEMUTimer *timer;
    bool expired;
} QcomAdrenoTimer;

/* Buffers of commands called from the ring buffer, and from there */
#define QCOM_ADRENO_MAX_IBS     4

typedef struct QcomAdrenoIb {
    uint64_t addr;
    uint32_t dwords;
} QcomAdrenoIb;

/* Groups of commands which draws need, and which run only if they changed */
#define QCOM_ADRENO_NUM_GROUPS  32

typedef struct QcomAdreno3d QcomAdreno3d;

/* Command processor. Most of its state is in the registers. */
typedef struct QcomAdrenoCp {
    QcomAdrenoIb ib[QCOM_ADRENO_MAX_IBS];
    uint32_t level;
    uint32_t marker;
    uint32_t predicates;
    bool running;
    bool waiting;
    bool protect;
    /* Preemption: buffers to run at a change, and where to save the context */
    QcomAdrenoIb preamble;
    QcomAdrenoIb postamble;
    uint64_t record;
    bool preempt;
    bool yield;
    bool leaving;
    bool leaving_protect;
    QcomAdrenoIb group[QCOM_ADRENO_NUM_GROUPS];
    uint32_t group_flags[QCOM_ADRENO_NUM_GROUPS];
    uint32_t groups_pending;
    uint32_t *payload;
    QEMUTimer *timer;
    QEMUBH *bh;
} QcomAdrenoCp;

/*
 * QEMU interface:
 *  + QOM property "memory": system memory of the SoC
 *  + QOM property "base": address of the registers in there
 *  + QOM property "gmu-dma": memory of the GMU, behind the SMMU
 *  + QOM property "gpu-dma": memory of the GPU, behind the SMMU
 *  + QOM property "rsc": the resource state coordinator of the GMU
 *  + QOM property "cluster-id": number of the CPU cluster of the GMU
 *  + Clock input "gmu-clk": clock of the GMU
 *  + unnamed GPIO inputs: interrupts of the GMU
 *  + named GPIO input "power-off": the power domain CX of the GPU is off
 *  + sysbus MMIO region 0: registers below those of the clock controller
 *  + sysbus MMIO region 1: registers above those
 *  + sysbus MMIO region 2: ACD, to be put over the clock controller
 *  + sysbus IRQ 0: interrupt of the GPU
 *  + sysbus IRQ 1: messages from the GMU (HFI)
 *  + sysbus IRQ 2: errors of the GMU
 */
struct QcomAdrenoState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion iomem_high;
    MemoryRegion iomem_acd;
    qemu_irq irq;
    qemu_irq hfi_irq;
    qemu_irq gmu_irq;

    uint32_t regs[QCOM_ADRENO_SIZE / 4];

    QcomAdrenoCp cp;
    QcomAdreno3d *gfx;

    /* GPU management unit (GMU) */
    CPUClusterState cluster;
    ARMv7MState armv7m;
    MemoryRegion view;
    MemoryRegion window[2];
    MemoryRegion itcm;
    MemoryRegion dtcm;
    MemoryRegion itcm_alias;
    MemoryRegion dtcm_alias;
    MemoryRegion dma_alias;
    Clock *clk;
    QcomAdrenoTimer timer[QCOM_ADRENO_NUM_TIMERS];
    QEMUTimer *watchdog;
    uint32_t acd_count;
    bool running;
    bool watchdog_expired;

    MemoryRegion *memory;
    MemoryRegion *gmu_dma;
    MemoryRegion *gpu_dma;
    AddressSpace gpu_as;
    QcomRpmhRscState *rsc;
    uint64_t base;
    uint32_t cluster_id;
};

#endif
