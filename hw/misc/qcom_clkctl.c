/*
 * Qualcomm clock controller (GCC, DISPCC, GPUCC, ...)
 *
 * These controllers are register files made of a few kinds of cells, placed
 * at SoC specific offsets.  Frequencies are not modelled, but the status
 * which software waits for follows the programming:
 *
 *  - PLLs lock when they are out of reset and in RUN mode, or when a vote
 *    register asks for them (hardware FSM mode);
 *  - root clock generators latch a new configuration on UPDATE, which then
 *    clears itself;
 *  - branch clocks report CLK_OFF unless enabled directly or by a vote;
 *  - power domains (GDSC) are powered unless collapsed, and tell the devices
 *    in them when they are not;
 *  - adaptive clock distribution units for CPUs (ACD) take over a register
 *    when told to, and then report it.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_clkctl.h"
#include "trace.h"

#define PLL_MODE_RESET_N        BIT(2)
#define PLL_MODE_LATCH_ACK_SHIFT 13
#define PLL_MODE_LATCH_INPUT    BIT(14)
#define PLL_MODE_UPDATE         BIT(22)
#define PLL_MODE_UPDATE_ACK_SHIFT 29
#define PLL_MODE_ACTIVE_FLAG    BIT(30)
#define PLL_MODE_LOCK_DET       BIT(31)
#define PLL_OPMODE_MASK         0x7
#define PLL_OPMODE_RUN          1

#define RCG_CMD_UPDATE          BIT(0)
#define RCG_CMD_ROOT_EN         BIT(1)
#define RCG_CMD_ROOT_OFF        BIT(31)

#define CBCR_CLK_ENABLE         BIT(0)
#define CBCR_NOC_FSM_SHIFT      28
#define CBCR_NOC_FSM_ON         2
#define CBCR_CLK_OFF            BIT(31)

#define ACD_WRITE               BIT(0)
#define ACD_WRITE_REG(v)        extract32(v, 1, 6)

#define GDSC_SW_COLLAPSE        BIT(0)
#define GDSC_PWR_ON             BIT(31)
#define GDSC_CFG                0x4
#define GDSC_CFG_POWER_DOWN     BIT(15)
#define GDSC_CFG_POWER_UP       BIT(16)

static bool clkctl_voted(QcomClkCtlState *s, const QcomClkEntry *e)
{
    return e->vote_mask && (s->regs[e->vote_reg / 4] & e->vote_mask);
}

/* A power domain stays on as long as its own or the shared register wants it */
static bool clkctl_gdsc_on(QcomClkCtlState *s, const QcomClkEntry *e)
{
    return !(s->regs[e->reg / 4] & GDSC_SW_COLLAPSE) ||
           (e->vote_mask && !(s->regs[e->vote_reg / 4] & e->vote_mask));
}

static uint32_t clkctl_status(QcomClkCtlState *s, const QcomClkEntry *e,
                              uint32_t val)
{
    switch (e->type) {
    case QCOM_CLK_PLL:
        val &= ~(PLL_MODE_LOCK_DET | PLL_MODE_ACTIVE_FLAG);
        if (clkctl_voted(s, e) ||
            ((val & PLL_MODE_RESET_N) &&
             (s->regs[(e->reg + e->opmode) / 4] & PLL_OPMODE_MASK) ==
             PLL_OPMODE_RUN)) {
            val |= PLL_MODE_LOCK_DET | PLL_MODE_ACTIVE_FLAG;
        }
        /* New settings apply at once; newer PLLs have the lower pair of bits */
        val = deposit32(val, PLL_MODE_LATCH_ACK_SHIFT, 1,
                        !!(val & PLL_MODE_LATCH_INPUT));
        val = deposit32(val, PLL_MODE_UPDATE_ACK_SHIFT, 1,
                        !!(val & PLL_MODE_UPDATE));
        break;
    case QCOM_CLK_RCG:
        val &= ~RCG_CMD_ROOT_OFF;
        if (!(val & RCG_CMD_ROOT_EN)) {
            val |= RCG_CMD_ROOT_OFF;
        }
        break;
    case QCOM_CLK_BRANCH:
        val &= ~(CBCR_CLK_OFF | 7 << CBCR_NOC_FSM_SHIFT);
        if ((val & CBCR_CLK_ENABLE) || clkctl_voted(s, e)) {
            val |= CBCR_NOC_FSM_ON << CBCR_NOC_FSM_SHIFT;
        } else {
            val |= CBCR_CLK_OFF;
        }
        break;
    case QCOM_CLK_GDSC:
        val &= ~GDSC_PWR_ON;
        if (clkctl_gdsc_on(s, e)) {
            val |= GDSC_PWR_ON;
        }
        break;
    case QCOM_CLK_POWER_VOTE:
        val = deposit32(val, 31, 1, val & 1);
        break;
    case QCOM_CLK_ACD_STATUS:
        val = s->regs[e->vote_reg / 4];
        val = (val & ACD_WRITE) && ACD_WRITE_REG(val) < 32 ?
              BIT(ACD_WRITE_REG(val)) : 0;
        break;
    case QCOM_CLK_GDSC_HW_CTRL:
        val &= ~GDSC_PWR_ON;
        if (!(s->regs[e->vote_reg / 4] & GDSC_SW_COLLAPSE)) {
            val |= GDSC_PWR_ON;
        }
        break;
    case QCOM_CLK_GDSC_ACK:
        val &= ~1;
        if (!(s->regs[e->vote_reg / 4] & GDSC_SW_COLLAPSE)) {
            val |= 1;
        }
        break;
    }
    return val;
}

static uint64_t clkctl_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomClkCtlState *s = opaque;
    uint32_t val = s->regs[offset / 4];
    const QcomClkEntry *e;

    e = g_hash_table_lookup(s->index, GUINT_TO_POINTER(offset + 1));
    if (e) {
        val = clkctl_status(s, e, val);
    } else if (offset >= GDSC_CFG) {
        e = g_hash_table_lookup(s->index,
                                GUINT_TO_POINTER(offset - GDSC_CFG + 1));
        if (e && e->type == QCOM_CLK_GDSC) {
            bool off = !clkctl_gdsc_on(s, e);

            val &= ~(GDSC_CFG_POWER_DOWN | GDSC_CFG_POWER_UP);
            val |= off ? GDSC_CFG_POWER_DOWN : GDSC_CFG_POWER_UP;
        }
    }
    trace_qcom_clkctl_read(s->name, offset, val);
    return val;
}

static void clkctl_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    QcomClkCtlState *s = opaque;
    const QcomClkEntry *e;

    trace_qcom_clkctl_write(s->name, offset, value);
    e = g_hash_table_lookup(s->index, GUINT_TO_POINTER(offset + 1));
    if (e && e->type == QCOM_CLK_RCG) {
        /* the switch to the new source and divider is immediate */
        value &= ~RCG_CMD_UPDATE;
    }
    s->regs[offset / 4] = value;
    if (e && e->type == QCOM_CLK_GDSC) {
        qemu_set_irq(s->power_off[e - s->clks], !clkctl_gdsc_on(s, e));
    }
}

static const MemoryRegionOps clkctl_ops = {
    .read = clkctl_read,
    .write = clkctl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void clkctl_reset(DeviceState *dev)
{
    QcomClkCtlState *s = QCOM_CLKCTL(dev);

    memset(s->regs, 0, s->size);
    for (size_t i = 0; i < s->num_clks; i++) {
        if (s->clks[i].type == QCOM_CLK_GDSC) {
            s->regs[s->clks[i].reg / 4] = GDSC_SW_COLLAPSE;
            s->regs[s->clks[i].vote_reg / 4] |= s->clks[i].vote_mask;
        }
    }
}

static void clkctl_realize(DeviceState *dev, Error **errp)
{
    QcomClkCtlState *s = QCOM_CLKCTL(dev);

    if (!s->size || s->size % 4 || !s->name) {
        error_setg(errp, "properties 'name' and 'size' must be set");
        return;
    }
    s->regs = g_malloc0(s->size);
    s->index = g_hash_table_new(NULL, NULL);
    s->power_off = g_new0(qemu_irq, s->num_clks);
    qdev_init_gpio_out_named(dev, s->power_off, "power-off", s->num_clks);
    for (size_t i = 0; i < s->num_clks; i++) {
        assert(s->clks[i].reg < s->size && s->clks[i].vote_reg < s->size);
        g_hash_table_insert(s->index, GUINT_TO_POINTER(s->clks[i].reg + 1),
                            (void *)&s->clks[i]);
    }
    memory_region_init_io(&s->iomem, OBJECT(s), &clkctl_ops, s, s->name,
                          s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static const Property clkctl_properties[] = {
    DEFINE_PROP_UINT32("size", QcomClkCtlState, size, 0),
    DEFINE_PROP_STRING("name", QcomClkCtlState, name),
};

static void clkctl_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm clock controller";
    dc->realize = clkctl_realize;
    /* needs its register tables */
    dc->user_creatable = false;
    device_class_set_legacy_reset(dc, clkctl_reset);
    device_class_set_props(dc, clkctl_properties);
}

DeviceState *qcom_clkctl_create(Object *parent, const char *name, hwaddr base,
                                uint32_t size, const QcomClkEntry *clks,
                                size_t num_clks)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_CLKCTL);
    QcomClkCtlState *s = QCOM_CLKCTL(dev);

    object_property_add_child(parent, name, OBJECT(dev));
    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint32(dev, "size", size);
    s->clks = clks;
    s->num_clks = num_clks;
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, base);
    return dev;
}

void qcom_clkctl_connect_power_off(DeviceState *dev, uint32_t reg,
                                   qemu_irq irq)
{
    QcomClkCtlState *s = QCOM_CLKCTL(dev);
    const QcomClkEntry *e = g_hash_table_lookup(s->index,
                                                GUINT_TO_POINTER(reg + 1));

    assert(e && e->type == QCOM_CLK_GDSC);
    qdev_connect_gpio_out_named(dev, "power-off", e - s->clks, irq);
}

static const TypeInfo clkctl_types[] = {
    {
        .name = TYPE_QCOM_CLKCTL,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomClkCtlState),
        .class_init = clkctl_class_init,
    },
};
DEFINE_TYPES(clkctl_types)
