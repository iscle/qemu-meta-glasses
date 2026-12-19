/*
 * Qualcomm XPUv3 access protection unit
 *
 * These units sit in front of memories and register blocks and filter
 * accesses by the domain of the master. The programming interface is
 * modelled: identification, resource group ranges, permissions and
 * ownership. Nothing is filtered: every access is allowed.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_xpu.h"
#include "migration/vmstate.h"

#define XPU_IDR0                0x000
#define   IDR0_TYPE_SHIFT       0       /* 2 bits, 0 is an address range MPU */
#define   IDR0_NRG_SHIFT        16      /* number of resource groups - 1 */
#define XPU_IDR1                0x004
#define XPU_IDR2                0x008
#define XPU_IDR3                0x00c
#define   IDR3_REV              0x30000000
#define XPU_RG                  0x1000
#define XPU_RG_STRIDE           0x40
#define   RG_LOCK               0x00
#define   RG_ENABLE             0x04
#define   RG_READ               0x18    /* one bit per domain */
#define   RG_WRITE              0x1c    /* one bit per domain */
#define   RG_OWNERS             0x30    /* one bit per domain */

/* Domains 0 and 7 share bit 0, bits 31 and 30 tell them apart */
#define XPU_DOMAIN_SHARED       0x00000001
#define XPU_DOMAIN_SPLIT        0xc0000000
#define XPU_DOMAINS             0xc000007f

#define XPU_ADDR_LSB            12
#define XPU_ADDR_MSB            35

static uint64_t xpu_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomXpuState *s = opaque;

    switch (offset) {
    case XPU_IDR0:
        return s->type << IDR0_TYPE_SHIFT |
               (s->groups - 1) << IDR0_NRG_SHIFT;
    case XPU_IDR1:
        /* resource group address bits, configuration and client widths */
        return XPU_ADDR_LSB | XPU_ADDR_MSB << 8 | XPU_ADDR_MSB << 24;
    case XPU_IDR2:
        return 0;
    case XPU_IDR3:
        return IDR3_REV;
    default:
        return s->regs[offset / 4];
    }
}

static uint32_t xpu_fix_shared(uint32_t domains)
{
    return domains & XPU_DOMAIN_SPLIT ? domains : domains & ~XPU_DOMAIN_SHARED;
}

/*
 * An owner gives the resource group up. That can't make others owners, and
 * takes away the access of the domain that leaves. Without owners the group
 * is free again.
 */
static uint32_t xpu_release(QcomXpuState *s, hwaddr rg, uint32_t old,
                            uint32_t value)
{
    uint32_t owners = old & value & XPU_DOMAINS;
    uint32_t leaving;

    if (owners & XPU_DOMAIN_SPLIT) {
        owners |= old & XPU_DOMAIN_SHARED;
    }
    owners = xpu_fix_shared(owners);
    leaving = old & ~owners & ~XPU_DOMAIN_SHARED;

    if (owners) {
        uint32_t *read = &s->regs[(rg + RG_READ) / 4];
        uint32_t *write = &s->regs[(rg + RG_WRITE) / 4];

        *read = xpu_fix_shared(*read & ~leaving);
        *write = xpu_fix_shared(*write & ~leaving);
    } else {
        s->regs[(rg + RG_LOCK) / 4] = 0;
        s->regs[(rg + RG_ENABLE) / 4] = 0;
    }
    return owners;
}

static void xpu_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomXpuState *s = opaque;
    uint32_t old = s->regs[offset / 4];

    if (offset >= XPU_RG &&
        offset < XPU_RG + (hwaddr)s->groups * XPU_RG_STRIDE &&
        offset % XPU_RG_STRIDE == RG_OWNERS && (value & old) != old) {
        value = xpu_release(s, QEMU_ALIGN_DOWN(offset, XPU_RG_STRIDE), old,
                            value);
    }
    s->regs[offset / 4] = value;
}

static const MemoryRegionOps xpu_ops = {
    .read = xpu_read,
    .write = xpu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void xpu_reset(DeviceState *dev)
{
    QcomXpuState *s = QCOM_XPU(dev);

    memset(s->regs, 0, s->words * 4);
}

static void xpu_realize(DeviceState *dev, Error **errp)
{
    QcomXpuState *s = QCOM_XPU(dev);

    if (!s->groups || s->groups > 1024 || s->type > 3) {
        error_setg(errp, "invalid XPU configuration");
        return;
    }
    s->words = ROUND_UP(XPU_RG + s->groups * XPU_RG_STRIDE, 0x1000) / 4;
    s->regs = g_new0(uint32_t, s->words);
    memory_region_init_io(&s->iomem, OBJECT(s), &xpu_ops, s, TYPE_QCOM_XPU,
                          s->words * 4);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static const VMStateDescription vmstate_xpu = {
    .name = TYPE_QCOM_XPU,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_VARRAY_UINT32(regs, QcomXpuState, words, 0,
                              vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    },
};

static const Property xpu_properties[] = {
    DEFINE_PROP_UINT32("unit-type", QcomXpuState, type, QCOM_XPU_MPU),
    DEFINE_PROP_UINT32("groups", QcomXpuState, groups, 1),
};

static void xpu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm XPU";
    dc->realize = xpu_realize;
    dc->vmsd = &vmstate_xpu;
    device_class_set_legacy_reset(dc, xpu_reset);
    device_class_set_props(dc, xpu_properties);
}

DeviceState *qcom_xpu_create(Object *parent, hwaddr base, QcomXpuType type,
                             uint32_t groups)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_XPU);

    object_property_add_child(parent, "xpu[*]", OBJECT(dev));
    qdev_prop_set_uint32(dev, "unit-type", type);
    qdev_prop_set_uint32(dev, "groups", groups);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    return dev;
}

static const TypeInfo xpu_types[] = {
    {
        .name = TYPE_QCOM_XPU,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomXpuState),
        .class_init = xpu_class_init,
    },
};
DEFINE_TYPES(xpu_types)
