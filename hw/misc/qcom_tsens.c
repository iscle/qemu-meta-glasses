/*
 * Qualcomm temperature sensors (TSENS) version 2
 *
 * A controller with 16 sensors, which compares their temperatures with limits
 * for interrupts. Measurements are always ready. All sensors have the same
 * temperature, from a property.
 *
 * Not implemented: the minimum and maximum limits, which reset the system, the
 * watchdog and the interrupt for cold temperatures.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_tsens.h"
#include "migration/vmstate.h"

#define SROT_VERSION            0x000
#define   VERSION_2_8           0x20080000      /* assumed */
#define SROT_CTRL               0x004
#define   CTRL_ENABLE           BIT(0)
#define   CTRL_RESET            BIT(1)
#define   CTRL_SENSOR_SHIFT     3

#define TM_INT_EN               0x004
#define   INT_EN_LOWER          BIT(0)
#define   INT_EN_UPPER          BIT(1)
#define   INT_EN_CRITICAL       BIT(2)
/* Bit n is for the lower and bit n + 16 for the upper limit of sensor n */
#define TM_UPLOW_STATUS         0x008
#define TM_UPLOW_CLEAR          0x00c
#define TM_UPLOW_MASK           0x010
#define TM_CRIT_STATUS          0x014
#define TM_CRIT_CLEAR           0x018
#define TM_CRIT_MASK            0x01c
#define TM_UPLOW_LIMIT          0x020
#define TM_CRIT_LIMIT           0x060
#define TM_SENSOR_STATUS        0x0a0
#define   STATUS_LOWER          BIT(17)
#define   STATUS_UPPER          BIT(18)
#define   STATUS_CRITICAL       BIT(19)
#define   STATUS_VALID          BIT(21)
#define TM_READY                0x0e4

static bool tsens_enabled(QcomTsensState *s, unsigned n)
{
    uint32_t ctrl = s->srot[SROT_CTRL / 4];

    return (ctrl & CTRL_ENABLE) && !(ctrl & CTRL_RESET) &&
           (ctrl & BIT(CTRL_SENSOR_SHIFT + n));
}

static void tsens_update(QcomTsensState *s)
{
    uint32_t uplow = 0, crit = 0, en = s->tm[TM_INT_EN / 4];

    for (unsigned n = 0; n < QCOM_TSENS_SENSORS; n++) {
        uint32_t limit = s->tm[TM_UPLOW_LIMIT / 4 + n];
        uint32_t status = 0;

        if (tsens_enabled(s, n)) {
            status = STATUS_VALID | (s->temperature & 0xfff);
            if (s->temperature < sextract32(limit, 0, 12)) {
                status |= STATUS_LOWER;
                uplow |= BIT(n);
            }
            if (s->temperature > sextract32(limit, 12, 12)) {
                status |= STATUS_UPPER;
                uplow |= BIT(n + 16);
            }
            if (s->temperature >
                sextract32(s->tm[TM_CRIT_LIMIT / 4 + n], 0, 12)) {
                status |= STATUS_CRITICAL;
                crit |= BIT(n);
            }
        }
        s->tm[TM_SENSOR_STATUS / 4 + n] = status;
    }

    /* The clear registers hold the interrupts off as long as they are set */
    uplow &= ~s->tm[TM_UPLOW_CLEAR / 4];
    crit &= ~s->tm[TM_CRIT_CLEAR / 4];
    s->tm[TM_UPLOW_STATUS / 4] = uplow;
    s->tm[TM_CRIT_STATUS / 4] = crit;
    uplow &= ~s->tm[TM_UPLOW_MASK / 4];
    crit &= ~s->tm[TM_CRIT_MASK / 4];
    qemu_set_irq(s->irq[0], ((en & INT_EN_LOWER) && (uplow & 0xffff)) ||
                            ((en & INT_EN_UPPER) && (uplow >> 16)));
    qemu_set_irq(s->irq[1], (en & INT_EN_CRITICAL) && crit);
}

static uint64_t tsens_tm_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTsensState *s = opaque;

    return s->tm[offset / 4];
}

static void tsens_tm_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    QcomTsensState *s = opaque;

    switch (offset) {
    case TM_UPLOW_STATUS:
    case TM_CRIT_STATUS:
    case TM_SENSOR_STATUS ... TM_SENSOR_STATUS + 4 * QCOM_TSENS_SENSORS - 1:
    case TM_READY:
        return;
    }
    s->tm[offset / 4] = value;
    tsens_update(s);
}

static uint64_t tsens_srot_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTsensState *s = opaque;

    return s->srot[offset / 4];
}

static void tsens_srot_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    QcomTsensState *s = opaque;

    if (offset != SROT_VERSION) {
        s->srot[offset / 4] = value;
        tsens_update(s);
    }
}

static const MemoryRegionOps tsens_tm_ops = {
    .read = tsens_tm_read,
    .write = tsens_tm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps tsens_srot_ops = {
    .read = tsens_srot_read,
    .write = tsens_srot_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tsens_reset(DeviceState *dev)
{
    QcomTsensState *s = QCOM_TSENS(dev);

    memset(s->tm, 0, sizeof(s->tm));
    memset(s->srot, 0, sizeof(s->srot));
    s->srot[SROT_VERSION / 4] = VERSION_2_8;
    s->tm[TM_READY / 4] = 1;
}

static void tsens_init(Object *obj)
{
    QcomTsensState *s = QCOM_TSENS(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->tm_iomem, obj, &tsens_tm_ops, s,
                          "qcom-tsens.tm", QCOM_TSENS_MMIO_SIZE);
    memory_region_init_io(&s->srot_iomem, obj, &tsens_srot_ops, s,
                          "qcom-tsens.srot", QCOM_TSENS_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->tm_iomem);
    sysbus_init_mmio(sbd, &s->srot_iomem);
    sysbus_init_irq(sbd, &s->irq[0]);
    sysbus_init_irq(sbd, &s->irq[1]);
}

static const VMStateDescription vmstate_tsens = {
    .name = TYPE_QCOM_TSENS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(tm, QcomTsensState, QCOM_TSENS_MMIO_SIZE / 4),
        VMSTATE_UINT32_ARRAY(srot, QcomTsensState, QCOM_TSENS_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tsens_properties[] = {
    DEFINE_PROP_INT32("temperature", QcomTsensState, temperature, 250),
};

static void tsens_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm temperature sensors";
    dc->vmsd = &vmstate_tsens;
    device_class_set_legacy_reset(dc, tsens_reset);
    device_class_set_props(dc, tsens_properties);
}

static const TypeInfo tsens_types[] = {
    {
        .name = TYPE_QCOM_TSENS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomTsensState),
        .instance_init = tsens_init,
        .class_init = tsens_class_init,
    },
};
DEFINE_TYPES(tsens_types)
