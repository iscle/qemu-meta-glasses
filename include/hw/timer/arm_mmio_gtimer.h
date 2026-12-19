/*
 * Arm memory-mapped Generic Timer
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_TIMER_ARM_MMIO_GTIMER_H
#define HW_TIMER_ARM_MMIO_GTIMER_H

#include "hw/core/sysbus.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_ARM_MMIO_GTIMER "arm-mmio-gtimer"
OBJECT_DECLARE_SIMPLE_TYPE(ArmMmioGtimerState, ARM_MMIO_GTIMER)

#define ARM_GTIMER_MAX_FRAMES   8
#define ARM_GTIMER_PAGE         0x1000

typedef struct ArmMmioGtimerTimer {
    struct ArmMmioGtimerState *s;
    QEMUTimer *qtimer;
    qemu_irq irq;
    bool virt;
    uint32_t frame;
    uint64_t cval;
    uint32_t ctl;
} ArmMmioGtimerTimer;

/*
 * sysbus MMIO region 0 is CNTCTLBase, 1 + 2n is CNTBaseN and 2 + 2n is
 * CNTEL0BaseN. Interrupt 2n is the physical and 2n + 1 the virtual timer of
 * frame n.
 */
struct ArmMmioGtimerState {
    SysBusDevice parent_obj;

    MemoryRegion ctl;
    struct {
        struct ArmMmioGtimerState *s;
        MemoryRegion base;
        MemoryRegion el0;
    } frame[ARM_GTIMER_MAX_FRAMES];

    uint32_t freq;
    uint32_t num_frames;

    uint32_t cntfrq;
    uint32_t cntnsar;
    uint32_t cntacr[ARM_GTIMER_MAX_FRAMES];
    uint32_t cntel0acr[ARM_GTIMER_MAX_FRAMES];
    uint64_t cntvoff[ARM_GTIMER_MAX_FRAMES];
    ArmMmioGtimerTimer timer[ARM_GTIMER_MAX_FRAMES][2];
};

#endif
