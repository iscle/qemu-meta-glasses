/*
 * Qualcomm VMID mapping table
 *
 * Bus masters that serve several owners have one of these. It looks up the
 * stream ID of a transaction in a table, and gives the transaction the VMID,
 * security state and memory attributes that the matching entry has. Access
 * protection units then use the VMID.
 *
 * The registers are those of an Arm SMMUv2 without its translation contexts.
 * The entries at 0xc00 and 0xe00 differ: they hold the attributes. What is
 * here was found out from the driver in Qualcomm's TrustZone firmware.
 *
 * Not implemented: transactions are not tagged, as nothing filters them, so
 * there are no faults either.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_vmidmt.h"
#include "migration/vmstate.h"

#define VMIDMT_SCR1             0x004
#define   SCR1_NS_CONTEXTS_SHIFT 8
#define VMIDMT_IDR0             0x020
#define   IDR0_CONTEXTS_SHIFT   0
#define   IDR0_ID_BITS_SHIFT    9
#define   IDR0_STREAM_MATCH     BIT(27)
#define VMIDMT_IDR1             0x024
#define   IDR1_SSD_BITS_SHIFT   8
#define VMIDMT_IDR2             0x028
#define   IDR2_ADDR_36_BITS     1
#define VMIDMT_IDR7             0x03c
#define VMIDMT_FSR              0x048
#define VMIDMT_FSRRESTORE       0x04c
#define VMIDMT_NS_FSR           0x448
#define VMIDMT_NS_FSRRESTORE    0x44c
#define VMIDMT_SMR              0x800
#define VMIDMT_ATTR             0xc00
#define VMIDMT_AUX_ATTR         0xe00
#define VMIDMT_TABLE_SIZE       0x200

static bool vmidmt_implemented(QcomVmidmtState *s, hwaddr offset)
{
    if (offset >= VMIDMT_SMR && offset < VMIDMT_SMR + VMIDMT_TABLE_SIZE) {
        return s->stream_match && (offset - VMIDMT_SMR) / 4 < s->contexts;
    }
    if (offset >= VMIDMT_ATTR) {
        return offset % VMIDMT_TABLE_SIZE / 4 < s->contexts;
    }
    return true;
}

static uint64_t vmidmt_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomVmidmtState *s = opaque;

    switch (offset) {
    case VMIDMT_IDR0:
        return s->contexts << IDR0_CONTEXTS_SHIFT |
               s->id_bits << IDR0_ID_BITS_SHIFT |
               (s->stream_match ? IDR0_STREAM_MATCH : 0);
    case VMIDMT_IDR1:
        return s->id_bits << IDR1_SSD_BITS_SHIFT;
    case VMIDMT_IDR2:
        return IDR2_ADDR_36_BITS;
    default:
        return s->regs[offset / 4];
    }
}

static void vmidmt_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    QcomVmidmtState *s = opaque;

    if (!vmidmt_implemented(s, offset)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: no entry at 0x%" HWADDR_PRIx "\n",
                      DEVICE(s)->canonical_path, offset);
        return;
    }
    switch (offset) {
    case VMIDMT_IDR0 ... VMIDMT_IDR7:
        break;
    case VMIDMT_FSR:
    case VMIDMT_NS_FSR:
        s->regs[offset / 4] &= ~value;
        break;
    case VMIDMT_FSRRESTORE:
    case VMIDMT_NS_FSRRESTORE:
        s->regs[offset / 4 - 1] = value;
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps vmidmt_ops = {
    .read = vmidmt_read,
    .write = vmidmt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void vmidmt_reset_hold(Object *obj, ResetType type)
{
    QcomVmidmtState *s = QCOM_VMIDMT(obj);

    memset(s->regs, 0, sizeof(s->regs));
    /* All entries are open to the non-secure side */
    s->regs[VMIDMT_SCR1 / 4] = s->contexts << SCR1_NS_CONTEXTS_SHIFT;
}

static void vmidmt_realize(DeviceState *dev, Error **errp)
{
    QcomVmidmtState *s = QCOM_VMIDMT(dev);

    if (!s->contexts || s->contexts > VMIDMT_TABLE_SIZE / 4 ||
        s->id_bits > 7) {
        error_setg(errp, "invalid number of contexts or width of stream IDs");
    }
}

static void vmidmt_init(Object *obj)
{
    QcomVmidmtState *s = QCOM_VMIDMT(obj);

    memory_region_init_io(&s->iomem, obj, &vmidmt_ops, s, TYPE_QCOM_VMIDMT,
                          VMIDMT_NUM_REGS * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_vmidmt = {
    .name = TYPE_QCOM_VMIDMT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomVmidmtState, VMIDMT_NUM_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static const Property vmidmt_properties[] = {
    DEFINE_PROP_UINT8("contexts", QcomVmidmtState, contexts, 1),
    DEFINE_PROP_UINT8("id-bits", QcomVmidmtState, id_bits, 0),
    DEFINE_PROP_BOOL("stream-match", QcomVmidmtState, stream_match, false),
};

static void vmidmt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm VMID mapping table";
    dc->realize = vmidmt_realize;
    dc->vmsd = &vmstate_vmidmt;
    rc->phases.hold = vmidmt_reset_hold;
    device_class_set_props(dc, vmidmt_properties);
}

static const TypeInfo vmidmt_types[] = {
    {
        .name = TYPE_QCOM_VMIDMT,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomVmidmtState),
        .instance_init = vmidmt_init,
        .class_init = vmidmt_class_init,
    },
};
DEFINE_TYPES(vmidmt_types)
