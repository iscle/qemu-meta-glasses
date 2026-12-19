/*
 * Qualcomm power domain controller (PDC)
 *
 * The PDC keeps running when a subsystem is off. It watches the interrupts
 * which can wake the subsystem, and then has RPMh turn on what the subsystem
 * needs. Each subsystem has a direct resource voter (DRV) with registers of
 * its own. On the way to the GIC, the PDC turns the interrupts into ones that
 * are active high.
 *
 * The registers for interrupts are those which the Linux driver uses
 * (drivers/irqchip/qcom-pdc.c), and those for the sequencer are partly known
 * from the driver for the GPU (drivers/gpu/drm/msm/adreno/a6xx_gmu.c).
 *
 * Timestamp units record when the subsystem was turned off and on. Firmware
 * which keeps statistics about this relies on them. Which unit is for what is
 * from the use of those of the application processors in TrustZone.
 *
 * Not implemented: the sequencer. Nothing depends on the order in which
 * resources are turned off and on; its registers hold values only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_pdc.h"
#include "migration/vmstate.h"

#define PDC_IRQ_CFG             0x110
#define   IRQ_CFG_TYPE          MAKE_64BIT_MASK(0, 3)
#define   IRQ_TYPE_LEVEL_LOW    0
#define   IRQ_TYPE_EDGE_FALLING 2
#define   IRQ_TYPE_EDGE_DUAL    7
#define PDC_VERSION             0x1000
#define PDC_PARAM_TIMESTAMP     0x1004
#define   PARAM_TIMESTAMP_UNITS_SHIFT 12
#define PDC_PARAM_SEQ           0x1008
#define   PARAM_SEQ_WORDS_SHIFT 16
#define PDC_PARAM_IRQ           0x100c
#define PDC_TIMESTAMP(n)        (0x1200 + (n) * 0x14)   /* valid, value */
#define PDC_TIMESTAMP_ENABLE(n) (0x5000 + (n) * 0x14)
#define PDC_READ_ONLY_END       PDC_TIMESTAMP(PDC_TIMESTAMP_UNITS)

#define PDC_TIMESTAMP_UNITS     4
#define UNIT_POWER_OFF          2
#define UNIT_POWER_ON           3
#define TIMESTAMP_HZ            19200000

static void pdc_update_pin(QcomPdcState *s, unsigned pin)
{
    const uint32_t *regs = s->drv[s->irq_drv].regs;
    bool level = extract32(s->level[pin / 32], pin % 32, 1);

    switch (regs[PDC_IRQ_CFG / 4 + pin] & IRQ_CFG_TYPE) {
    case IRQ_TYPE_LEVEL_LOW:
    case IRQ_TYPE_EDGE_FALLING:
        level = !level;
        break;
    }
    qemu_set_irq(s->out[pin], level);
}

static void pdc_set_pin(void *opaque, int pin, int level)
{
    QcomPdcState *s = opaque;
    uint32_t type = s->drv[s->irq_drv].regs[PDC_IRQ_CFG / 4 + pin];

    if (extract32(s->level[pin / 32], pin % 32, 1) == !!level) {
        return;
    }
    s->level[pin / 32] = deposit32(s->level[pin / 32], pin % 32, 1, !!level);
    if ((type & IRQ_CFG_TYPE) == IRQ_TYPE_EDGE_DUAL) {
        qemu_irq_pulse(s->out[pin]);
        return;
    }
    pdc_update_pin(s, pin);
}

static void pdc_set_power_off(void *opaque, int drv, int level)
{
    QcomPdcState *s = opaque;
    uint32_t *regs = s->drv[drv].regs;
    unsigned unit = level ? UNIT_POWER_OFF : UNIT_POWER_ON;
    uint64_t now = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                            TIMESTAMP_HZ, NANOSECONDS_PER_SECOND);

    if (regs[PDC_TIMESTAMP_ENABLE(unit) / 4] & 1) {
        regs[PDC_TIMESTAMP(unit) / 4] = 1;
        regs[PDC_TIMESTAMP(unit) / 4 + 1] = now;
        regs[PDC_TIMESTAMP(unit) / 4 + 2] = extract64(now, 32, 24);
    }
}

static uint64_t pdc_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPdcDrv *d = opaque;

    return d->regs[offset / 4];
}

static void pdc_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomPdcDrv *d = opaque;
    QcomPdcState *s = d->pdc;

    if (offset >= PDC_VERSION && offset < PDC_READ_ONLY_END) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only register 0x%" HWADDR_PRIx "\n",
                      DEVICE(s)->canonical_path, offset);
        return;
    }
    d->regs[offset / 4] = value;
    if (d == &s->drv[s->irq_drv] && offset >= PDC_IRQ_CFG &&
        offset < PDC_IRQ_CFG + s->num_pins * 4) {
        pdc_update_pin(s, (offset - PDC_IRQ_CFG) / 4);
    }
}

static const MemoryRegionOps pdc_ops = {
    .read = pdc_read,
    .write = pdc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void pdc_reset_hold(Object *obj, ResetType type)
{
    QcomPdcState *s = QCOM_PDC(obj);

    for (unsigned n = 0; n < s->num_drvs; n++) {
        uint32_t *regs = s->drv[n].regs;

        memset(regs, 0, PDC_DRV_SIZE);
        for (unsigned pin = 0; pin < s->num_pins; pin++) {
            regs[PDC_IRQ_CFG / 4 + pin] = 4;
        }
        regs[PDC_VERSION / 4] = s->version;
        regs[PDC_PARAM_TIMESTAMP / 4] = PDC_TIMESTAMP_UNITS <<
                                        PARAM_TIMESTAMP_UNITS_SHIFT;
        regs[PDC_PARAM_SEQ / 4] = s->seq_words << PARAM_SEQ_WORDS_SHIFT;
        regs[PDC_PARAM_IRQ / 4] = s->num_pins;
    }
}

static void pdc_realize(DeviceState *dev, Error **errp)
{
    QcomPdcState *s = QCOM_PDC(dev);

    if (!s->num_drvs || s->num_drvs > PDC_MAX_DRVS ||
        s->num_pins > PDC_MAX_PINS || s->irq_drv >= s->num_drvs ||
        s->seq_words > UINT8_MAX) {
        error_setg(errp, "invalid configuration");
        return;
    }
    s->drv = g_new0(QcomPdcDrv, s->num_drvs);
    memory_region_init(&s->container, OBJECT(dev), TYPE_QCOM_PDC,
                       (uint64_t)s->num_drvs * PDC_DRV_SIZE);
    for (unsigned n = 0; n < s->num_drvs; n++) {
        QcomPdcDrv *d = &s->drv[n];

        d->pdc = s;
        memory_region_init_io(&d->iomem, OBJECT(dev), &pdc_ops, d,
                              "qcom-pdc.drv", PDC_DRV_SIZE);
        memory_region_add_subregion(&s->container, n * PDC_DRV_SIZE,
                                    &d->iomem);
    }
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->container);
    qdev_init_gpio_in(dev, pdc_set_pin, s->num_pins);
    qdev_init_gpio_in_named(dev, pdc_set_power_off, "power-off", s->num_drvs);
    qdev_init_gpio_out(dev, s->out, s->num_pins);
}

static void pdc_finalize(Object *obj)
{
    g_free(QCOM_PDC(obj)->drv);
}

static const VMStateDescription vmstate_pdc_drv = {
    .name = "qcom-pdc/drv",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomPdcDrv, PDC_NUM_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_pdc = {
    .name = TYPE_QCOM_PDC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_VARRAY_POINTER_UINT32(drv, QcomPdcState, num_drvs,
                                             vmstate_pdc_drv, QcomPdcDrv),
        VMSTATE_UINT32_ARRAY(level, QcomPdcState, PDC_MAX_PINS / 32),
        VMSTATE_END_OF_LIST()
    },
};

static const Property pdc_properties[] = {
    DEFINE_PROP_UINT32("num-drvs", QcomPdcState, num_drvs, 1),
    DEFINE_PROP_UINT32("num-pins", QcomPdcState, num_pins, 0),
    DEFINE_PROP_UINT32("irq-drv", QcomPdcState, irq_drv, 0),
    DEFINE_PROP_UINT32("version", QcomPdcState, version, 0x00020700),
    DEFINE_PROP_UINT32("seq-words", QcomPdcState, seq_words, 64),
};

static void pdc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm power domain controller";
    dc->realize = pdc_realize;
    dc->vmsd = &vmstate_pdc;
    rc->phases.hold = pdc_reset_hold;
    device_class_set_props(dc, pdc_properties);
}

static const TypeInfo pdc_types[] = {
    {
        .name = TYPE_QCOM_PDC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomPdcState),
        .instance_finalize = pdc_finalize,
        .class_init = pdc_class_init,
    },
};
DEFINE_TYPES(pdc_types)
