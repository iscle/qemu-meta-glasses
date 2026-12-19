/*
 * Qualcomm top level mode multiplexer (TLMM): GPIO controller
 *
 * Each GPIO has a page with registers for the function, pull and drive of the
 * pad, its level, and its interrupt. The interrupts of all pads are combined
 * into one for each target processor.
 *
 * The registers are those which the Linux driver uses for the SoCs since the
 * SM8450 (drivers/pinctrl/qcom).
 *
 * Not implemented: functions other than GPIO. The peripherals are connected
 * to their counterparts directly, and a pad with such a function has the level
 * of its pull. The access control registers hold values only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/gpio/qcom_tlmm.h"
#include "migration/vmstate.h"
#include "trace.h"

enum {
    GPIO_CFG,
    GPIO_IN_OUT,
    GPIO_INTR_CFG,
    GPIO_INTR_STATUS,
    /* Known from Qualcomm's boot loader, for access control */
    GPIO_ID_STATUS,
    GPIO_ACCESS,
};

#define CFG_PULL(v)             extract32(v, 0, 2)
#define   PULL_NONE             0
#define   PULL_DOWN             1
#define   PULL_KEEPER           2
#define   PULL_UP               3
#define CFG_FUNC(v)             extract32(v, 2, 4)
#define   FUNC_GPIO             0
#define CFG_OUTPUT_ENABLE       BIT(9)

#define IN                      BIT(0)
#define OUT                     BIT(1)

#define INTR_ENABLE             BIT(0)
#define INTR_POLARITY_HIGH      BIT(1)
#define INTR_DETECTION(v)       extract32(v, 2, 2)
#define   DETECT_LEVEL          0
#define   DETECT_RISING         1
#define   DETECT_FALLING        2
#define   DETECT_BOTH           3
#define INTR_RAW_STATUS_ENABLE  BIT(4)
#define INTR_TARGET(v)          extract32(v, 5, 3)

static void tlmm_update_irqs(QcomTlmmState *s)
{
    uint32_t pending = 0;

    for (unsigned i = 0; i < s->num_gpios; i++) {
        uint32_t cfg = s->gpio[i].regs[GPIO_INTR_CFG];

        if ((cfg & INTR_ENABLE) && s->gpio[i].regs[GPIO_INTR_STATUS]) {
            pending |= BIT(INTR_TARGET(cfg));
        }
    }
    for (unsigned i = 0; i < TLMM_NUM_TARGETS; i++) {
        qemu_set_irq(s->irq[i], extract32(pending, i, 1));
    }
}

/* Latch the interrupt of a level, which comes back if it is acknowledged */
static void tlmm_check_level(QcomTlmmGpio *g)
{
    uint32_t cfg = g->regs[GPIO_INTR_CFG];

    if ((cfg & INTR_RAW_STATUS_ENABLE) &&
        INTR_DETECTION(cfg) == DETECT_LEVEL &&
        g->level == !!(cfg & INTR_POLARITY_HIGH)) {
        g->regs[GPIO_INTR_STATUS] = 1;
    }
}

static void tlmm_update_pad(QcomTlmmState *s, unsigned n)
{
    QcomTlmmGpio *g = &s->gpio[n];
    uint32_t cfg = g->regs[GPIO_CFG];
    uint32_t intr = g->regs[GPIO_INTR_CFG];
    bool level;

    if ((cfg & CFG_OUTPUT_ENABLE) && CFG_FUNC(cfg) == FUNC_GPIO) {
        level = g->regs[GPIO_IN_OUT] & OUT;
    } else if (g->external >= 0) {
        level = g->external;
    } else {
        switch (CFG_PULL(cfg)) {
        case PULL_UP:
            level = true;
            break;
        case PULL_KEEPER:
            level = g->level;
            break;
        case PULL_DOWN:
        case PULL_NONE:
        default:
            level = false;
            break;
        }
    }

    if (level == g->level) {
        return;
    }
    trace_qcom_tlmm_level(n, level);
    g->level = level;
    qemu_set_irq(s->out[n], level);
    if ((intr & INTR_RAW_STATUS_ENABLE) &&
        (INTR_DETECTION(intr) & (level ? DETECT_RISING : DETECT_FALLING))) {
        g->regs[GPIO_INTR_STATUS] = 1;
    }
    tlmm_check_level(g);
    tlmm_update_irqs(s);
}

static void tlmm_set_external(void *opaque, int n, int level)
{
    QcomTlmmState *s = opaque;

    s->gpio[n].external = level < 0 ? -1 : !!level;
    tlmm_update_pad(s, n);
}

static uint64_t tlmm_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTlmmState *s = opaque;
    unsigned n = offset / TLMM_GPIO_SIZE;
    unsigned reg = offset % TLMM_GPIO_SIZE / 4;
    uint32_t value = 0;

    if (reg < TLMM_NUM_REGS) {
        value = s->gpio[n].regs[reg];
        if (reg == GPIO_IN_OUT && s->gpio[n].level) {
            value |= IN;
        }
    } else {
        qemu_log_mask(LOG_UNIMP, "%s: read from offset 0x%" HWADDR_PRIx "\n",
                      TYPE_QCOM_TLMM, offset);
    }
    trace_qcom_tlmm_read(n, reg * 4, value);
    return value;
}

static void tlmm_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomTlmmState *s = opaque;
    unsigned n = offset / TLMM_GPIO_SIZE;
    unsigned reg = offset % TLMM_GPIO_SIZE / 4;
    QcomTlmmGpio *g = &s->gpio[n];

    trace_qcom_tlmm_write(n, reg * 4, value);
    switch (reg) {
    case GPIO_CFG:
        g->regs[reg] = value;
        tlmm_update_pad(s, n);
        break;
    case GPIO_IN_OUT:
        g->regs[reg] = value & OUT;
        tlmm_update_pad(s, n);
        break;
    case GPIO_INTR_CFG:
        g->regs[reg] = value;
        tlmm_check_level(g);
        tlmm_update_irqs(s);
        break;
    case GPIO_INTR_STATUS:
        g->regs[reg] &= value;
        tlmm_check_level(g);
        tlmm_update_irqs(s);
        break;
    case GPIO_ACCESS:
        g->regs[reg] = value;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: write to offset 0x%" HWADDR_PRIx "\n",
                      TYPE_QCOM_TLMM, offset);
        break;
    }
}

static const MemoryRegionOps tlmm_ops = {
    .read = tlmm_read,
    .write = tlmm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void tlmm_reset_hold(Object *obj, ResetType type)
{
    QcomTlmmState *s = QCOM_TLMM(obj);

    for (unsigned i = 0; i < s->num_gpios; i++) {
        QcomTlmmGpio *g = &s->gpio[i];

        memset(g->regs, 0, sizeof(g->regs));
        /* Inputs with a weak pull-down */
        g->regs[GPIO_CFG] = PULL_DOWN;
        g->level = g->external > 0;
    }
}

static void tlmm_reset_exit(Object *obj, ResetType type)
{
    QcomTlmmState *s = QCOM_TLMM(obj);

    for (unsigned i = 0; i < s->num_gpios; i++) {
        qemu_set_irq(s->out[i], s->gpio[i].level);
    }
    tlmm_update_irqs(s);
}

static void tlmm_realize(DeviceState *dev, Error **errp)
{
    QcomTlmmState *s = QCOM_TLMM(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (!s->num_gpios || s->num_gpios > TLMM_MAX_GPIOS) {
        error_setg(errp, "invalid number of GPIOs");
        return;
    }
    memory_region_init_io(&s->iomem, OBJECT(dev), &tlmm_ops, s,
                          TYPE_QCOM_TLMM, s->num_gpios * TLMM_GPIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (unsigned i = 0; i < TLMM_NUM_TARGETS; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    for (unsigned i = 0; i < s->num_gpios; i++) {
        s->gpio[i].external = -1;
    }
    qdev_init_gpio_in(dev, tlmm_set_external, s->num_gpios);
    qdev_init_gpio_out(dev, s->out, s->num_gpios);
}

static const VMStateDescription vmstate_tlmm_gpio = {
    .name = "qcom-tlmm/gpio",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomTlmmGpio, TLMM_NUM_REGS),
        VMSTATE_INT32(external, QcomTlmmGpio),
        VMSTATE_BOOL(level, QcomTlmmGpio),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_tlmm = {
    .name = TYPE_QCOM_TLMM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(gpio, QcomTlmmState, TLMM_MAX_GPIOS, 1,
                             vmstate_tlmm_gpio, QcomTlmmGpio),
        VMSTATE_END_OF_LIST()
    },
};

static const Property tlmm_properties[] = {
    DEFINE_PROP_UINT32("num-gpios", QcomTlmmState, num_gpios, 0),
};

static void tlmm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm top level mode multiplexer";
    dc->realize = tlmm_realize;
    dc->vmsd = &vmstate_tlmm;
    rc->phases.hold = tlmm_reset_hold;
    rc->phases.exit = tlmm_reset_exit;
    device_class_set_props(dc, tlmm_properties);
}

static const TypeInfo tlmm_types[] = {
    {
        .name = TYPE_QCOM_TLMM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomTlmmState),
        .class_init = tlmm_class_init,
    },
};
DEFINE_TYPES(tlmm_types)
