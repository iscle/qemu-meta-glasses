/*
 * Qualcomm top level mode multiplexer (TLMM): GPIO controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_GPIO_QCOM_TLMM_H
#define HW_GPIO_QCOM_TLMM_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_TLMM "qcom-tlmm"
OBJECT_DECLARE_SIMPLE_TYPE(QcomTlmmState, QCOM_TLMM)

#define TLMM_MAX_GPIOS      256
#define TLMM_NUM_REGS       6
#define TLMM_NUM_TARGETS    8
#define TLMM_GPIO_SIZE      0x1000

typedef struct QcomTlmmGpio {
    uint32_t regs[TLMM_NUM_REGS];
    /* What the board drives the pad with: 0, 1, or -1 if it doesn't */
    int32_t external;
    /* Level of the pad, and as of when the interrupt was last checked */
    bool level;
} QcomTlmmGpio;

/*
 * QEMU interface:
 *  + QOM property "num-gpios"
 *  + sysbus MMIO region 0: registers, one page for each GPIO
 *  + sysbus IRQs 0-7: summary interrupts, one for each target processor
 *  + unnamed GPIO inputs: levels the board drives the pads with; a negative
 *    level releases the pad
 *  + unnamed GPIO outputs: levels of the pads
 */
struct QcomTlmmState {
    SysBusDevice parent_obj;

    uint32_t num_gpios;

    MemoryRegion iomem;
    QcomTlmmGpio gpio[TLMM_MAX_GPIOS];
    qemu_irq irq[TLMM_NUM_TARGETS];
    qemu_irq out[TLMM_MAX_GPIOS];
};

#endif
