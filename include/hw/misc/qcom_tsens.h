/*
 * Qualcomm temperature sensors (TSENS) version 2
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_TSENS_H
#define HW_MISC_QCOM_TSENS_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_TSENS "qcom-tsens"
OBJECT_DECLARE_SIMPLE_TYPE(QcomTsensState, QCOM_TSENS)

#define QCOM_TSENS_SENSORS      16
#define QCOM_TSENS_MMIO_SIZE    0x1000

/*
 * QEMU interface:
 *  + QOM property "temperature": of all sensors, in units of 0.1 degrees
 *  + sysbus MMIO region 0: the registers for measurements (TM)
 *  + sysbus MMIO region 1: the registers for configuration (SROT)
 *  + sysbus IRQ 0: a temperature is above the upper or below the lower limit
 *  + sysbus IRQ 1: a temperature is above the critical limit
 */
struct QcomTsensState {
    SysBusDevice parent_obj;

    MemoryRegion tm_iomem;
    MemoryRegion srot_iomem;
    qemu_irq irq[2];

    int32_t temperature;
    uint32_t tm[QCOM_TSENS_MMIO_SIZE / 4];
    uint32_t srot[QCOM_TSENS_MMIO_SIZE / 4];
};

#endif
