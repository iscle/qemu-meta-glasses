/*
 * Qualcomm inline crypto engine (ICE)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_ICE_H
#define HW_MISC_QCOM_ICE_H

#include "hw/core/sysbus.h"
#include "hw/misc/qcom_hwkm.h"
#include "qom/object.h"

#define TYPE_QCOM_ICE "qcom-ice"
OBJECT_DECLARE_SIMPLE_TYPE(QcomIceState, QCOM_ICE)

#define QCOM_ICE_MMIO_SIZE      0x8000
#define QCOM_ICE_SLOTS          32

/*
 * QEMU interface:
 *  + QOM property "hwkm": the key manager, which has the keys
 *  + sysbus MMIO region 0: registers
 *  + implements TYPE_CQHCI_CRYPTO_IF for the storage host controller
 */
struct QcomIceState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    QcomHwkmState *hwkm;
    uint32_t regs[QCOM_ICE_MMIO_SIZE / 4];
};

#endif
