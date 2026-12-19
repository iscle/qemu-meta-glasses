/*
 * Qualcomm VMID mapping table
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_QCOM_VMIDMT_H
#define HW_MISC_QCOM_VMIDMT_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_VMIDMT "qcom-vmidmt"
OBJECT_DECLARE_SIMPLE_TYPE(QcomVmidmtState, QCOM_VMIDMT)

#define VMIDMT_NUM_REGS         (0x1000 / 4)

/*
 * QEMU interface:
 *  + QOM property "contexts": number of entries
 *  + QOM property "stream-match": whether entries have a stream match
 *    register; otherwise the stream ID is the number of the entry
 *  + QOM property "id-bits": width of stream IDs
 *  + sysbus MMIO region 0: the registers
 */
struct QcomVmidmtState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint8_t contexts;
    uint8_t id_bits;
    bool stream_match;
    uint32_t regs[VMIDMT_NUM_REGS];
};

#endif
