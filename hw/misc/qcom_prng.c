/*
 * Qualcomm PRNG
 *
 * The first page holds the control registers, the following ones are the
 * execution environments through which each master reads random words.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "hw/core/sysbus.h"
#include "hw/misc/qcom_simple.h"
#include "migration/vmstate.h"

#define PRNG_PAGE       0x1000
#define PRNG_PAGES      0x10

#define PRNG_DATA_OUT   0x000
#define PRNG_STATUS     0x004
#define   STATUS_DATA_AVAIL BIT(0)

OBJECT_DECLARE_SIMPLE_TYPE(QcomPrngState, QCOM_PRNG)

struct QcomPrngState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    uint32_t regs[PRNG_PAGE * PRNG_PAGES / 4];
};

static uint64_t qcom_prng_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPrngState *s = opaque;
    uint32_t val;

    if (offset >= PRNG_PAGE) {
        switch (offset % PRNG_PAGE) {
        case PRNG_DATA_OUT:
            qemu_guest_getrandom_nofail(&val, sizeof(val));
            return val;
        case PRNG_STATUS:
            return s->regs[offset / 4] | STATUS_DATA_AVAIL;
        }
    }
    return s->regs[offset / 4];
}

static void qcom_prng_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    QcomPrngState *s = opaque;

    s->regs[offset / 4] = value;
}

static const MemoryRegionOps qcom_prng_ops = {
    .read = qcom_prng_read,
    .write = qcom_prng_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void qcom_prng_reset(DeviceState *dev)
{
    QcomPrngState *s = QCOM_PRNG(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void qcom_prng_init(Object *obj)
{
    QcomPrngState *s = QCOM_PRNG(obj);

    memory_region_init_io(&s->iomem, obj, &qcom_prng_ops, s, TYPE_QCOM_PRNG,
                          PRNG_PAGE * PRNG_PAGES);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_qcom_prng = {
    .name = TYPE_QCOM_PRNG,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomPrngState, PRNG_PAGE * PRNG_PAGES / 4),
        VMSTATE_END_OF_LIST()
    },
};

static void qcom_prng_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm PRNG";
    dc->vmsd = &vmstate_qcom_prng;
    device_class_set_legacy_reset(dc, qcom_prng_reset);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo qcom_prng_types[] = {
    {
        .name = TYPE_QCOM_PRNG,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomPrngState),
        .instance_init = qcom_prng_init,
        .class_init = qcom_prng_class_init,
    },
};
DEFINE_TYPES(qcom_prng_types)
