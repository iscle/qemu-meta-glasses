/*
 * Qualcomm SPMI PMIC arbiter, version 7
 *
 * Software reaches each PMIC peripheral through a channel (APID). A table in
 * the arbiter maps channels to a slave and a peripheral, so that access rights
 * can be given per peripheral. Writes go through one register frame per
 * channel, reads through "observer" frames, of which each execution
 * environment (EE) has its own set.
 *
 * The PMICs send their interrupts over the bus as well. The arbiter keeps
 * them per channel, and raises the interrupt of the EE which owns the channel.
 *
 * Not modelled: access rights.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_spmi.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Offsets from the base of the core block */
#define ARB_VERSION             0x000000
#define   VERSION_7             0x70000000
#define ARB_FEATURES            0x000004
#define ARB_FEATURES1           0x000008
#define ARB_APID_MAP            0x002000
#define   MAP_IRQ_OWNER         BIT(24)
#define ARB_CNFG(bus)           (0x02c000 + (bus) * 0x5000)
#define CNFG_MASTER_STATUS      0x028
#define   MASTER_STATUS_IDLE    BIT(0)
/* From here on, the owner of each channel */
#define ARB_OWNER(bus)          (ARB_CNFG(bus) + 0x1000)
#define   OWNER(v)              extract32(v, 0, 3)
#define ARB_OBSERVER            0x040000
#define   OBSERVER_EE_SIZE      0x8000
#define   OBSERVER_APID_SIZE    0x20
/* For each EE, a bitmap of the channels with interrupts */
#define ARB_OWNER_STATUS(bus)   (0x0c0000 + (bus) * 0x10000)
#define   OWNER_STATUS_EE_SIZE  0x1000
#define ARB_CHANNELS            0x100000
#define   CHANNEL_SIZE          0x1000

/* Register frame of a channel */
#define CH_CMD                  0x00
#define CH_CONFIG               0x04
#define CH_STATUS               0x08
#define   STATUS_DONE           BIT(0)
#define   STATUS_FAILURE        BIT(1)
#define CH_WDATA0               0x10
#define CH_WDATA1               0x14
#define CH_RDATA0               0x18
#define CH_RDATA1               0x1c
#define CH_IRQ_ENABLE           0x100
#define   IRQ_ENABLE            BIT(0)
#define CH_IRQ_STATUS           0x104
#define CH_IRQ_CLEAR            0x108

enum {
    OP_EXT_WRITEL = 0,
    OP_EXT_READL = 1,
    OP_EXT_WRITE = 2,
    OP_RESET = 3,
    OP_SLEEP = 4,
    OP_SHUTDOWN = 5,
    OP_WAKEUP = 6,
    OP_EXT_READ = 13,
    OP_WRITE = 14,
    OP_READ = 15,
    OP_ZERO_WRITE = 16,
};

void qcom_spmi_arb_attach(QcomSpmiArbState *s, unsigned bus, unsigned sid,
                          QcomPmicState *pmic)
{
    assert(bus < SPMI_ARB_NUM_BUSES && sid < SPMI_NUM_SIDS);
    s->pmic[bus][sid] = pmic;
    pmic->arb = s;
    pmic->bus = bus;
    pmic->sid = sid;
}

/* The tables and bitmaps for each bus count its channels from 0 */
static unsigned spmi_owner(QcomSpmiArbState *s, unsigned apid)
{
    unsigned bus = apid >= s->apids[0];
    unsigned n = bus ? apid - s->apids[0] : apid;

    return OWNER(s->cfg[(ARB_OWNER(bus) + n * 4) / 4]);
}

static bool spmi_irq_pending(QcomSpmiArbState *s, unsigned apid)
{
    return (s->periph_irq[apid].enable & IRQ_ENABLE) &&
           s->periph_irq[apid].status;
}

static void spmi_update_irqs(QcomSpmiArbState *s)
{
    uint32_t pending = 0;

    for (unsigned apid = 0; apid < s->apids[0] + s->apids[1]; apid++) {
        if (spmi_irq_pending(s, apid)) {
            pending |= BIT(spmi_owner(s, apid));
        }
    }
    for (unsigned ee = 0; ee < SPMI_ARB_NUM_EES; ee++) {
        qemu_set_irq(s->irq[ee], extract32(pending, ee, 1));
    }
}

static uint32_t spmi_owner_status(QcomSpmiArbState *s, unsigned bus,
                                  unsigned ee, unsigned word)
{
    uint32_t value = 0;

    for (unsigned i = 0; i < 32; i++) {
        unsigned n = word * 32 + i;
        unsigned apid = bus ? s->apids[0] + n : n;

        if (n < s->apids[bus] && spmi_owner(s, apid) == ee &&
            spmi_irq_pending(s, apid)) {
            value |= BIT(i);
        }
    }
    return value;
}

void qcom_spmi_arb_interrupt(QcomSpmiArbState *s, unsigned bus, unsigned sid,
                             uint8_t periph, uint8_t mask)
{
    unsigned first = bus ? s->apids[0] : 0;

    for (unsigned apid = first; apid < first + s->apids[bus]; apid++) {
        uint32_t map = s->cfg[(ARB_APID_MAP + apid * 4) / 4];

        if ((map & MAP_IRQ_OWNER) && extract32(map, 16, 4) == sid &&
            extract32(map, 8, 8) == periph) {
            trace_qcom_spmi_interrupt(bus, sid, periph, mask, apid);
            s->periph_irq[apid].status |= mask;
            spmi_update_irqs(s);
            return;
        }
    }
}

static void spmi_command(QcomSpmiArbState *s, QcomSpmiChannel *ch,
                         unsigned apid, uint32_t cmd)
{
    unsigned bus = apid >= s->apids[0];
    uint32_t map = s->cfg[(ARB_APID_MAP + apid * 4) / 4];
    unsigned sid = extract32(map, 16, 4);
    uint16_t addr = deposit32(extract32(cmd, 4, 8), 8, 8, extract32(map, 8, 8));
    unsigned op = extract32(cmd, 27, 5);
    unsigned len = extract32(cmd, 0, 3) + 1;
    QcomPmicState *pmic = s->pmic[bus][sid];
    uint8_t data[8] = { 0 };

    ch->cmd = cmd;
    if (!pmic) {
        ch->status = STATUS_DONE | STATUS_FAILURE;
        trace_qcom_spmi_no_slave(bus, sid, addr, op);
        return;
    }
    ch->status = STATUS_DONE;
    switch (op) {
    case OP_EXT_WRITEL:
    case OP_EXT_WRITE:
    case OP_WRITE:
        stl_le_p(data, ch->wdata[0]);
        stl_le_p(data + 4, ch->wdata[1]);
        /* fall through */
    case OP_ZERO_WRITE:
        for (unsigned i = 0; i < len; i++) {
            trace_qcom_spmi_write(bus, sid, addr + i, data[i]);
            qcom_pmic_write(pmic, addr + i, data[i]);
        }
        break;
    case OP_EXT_READL:
    case OP_EXT_READ:
    case OP_READ:
        for (unsigned i = 0; i < len; i++) {
            data[i] = qcom_pmic_read(pmic, addr + i);
            trace_qcom_spmi_read(bus, sid, addr + i, data[i]);
        }
        ch->rdata[0] = ldl_le_p(data);
        ch->rdata[1] = ldl_le_p(data + 4);
        break;
    case OP_RESET:
    case OP_SLEEP:
    case OP_SHUTDOWN:
    case OP_WAKEUP:
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad command 0x%08x\n",
                      TYPE_QCOM_SPMI_ARB, cmd);
        ch->status |= STATUS_FAILURE;
        break;
    }
}

static uint32_t spmi_channel_read(QcomSpmiChannel *ch, hwaddr reg)
{
    switch (reg) {
    case CH_CMD:
        return ch->cmd;
    case CH_STATUS:
        return ch->status;
    case CH_WDATA0:
    case CH_WDATA1:
        return ch->wdata[(reg - CH_WDATA0) / 4];
    case CH_RDATA0:
    case CH_RDATA1:
        return ch->rdata[(reg - CH_RDATA0) / 4];
    default:
        return 0;
    }
}

static uint64_t spmi_arb_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomSpmiArbState *s = opaque;

    if (offset >= ARB_OBSERVER &&
        offset < ARB_OBSERVER + SPMI_ARB_NUM_EES * OBSERVER_EE_SIZE) {
        hwaddr o = offset - ARB_OBSERVER;

        return spmi_channel_read(&s->ch[1 + o / OBSERVER_EE_SIZE]
                                       [o % OBSERVER_EE_SIZE /
                                        OBSERVER_APID_SIZE],
                                 o % OBSERVER_APID_SIZE);
    }
    for (unsigned bus = 0; bus < SPMI_ARB_NUM_BUSES; bus++) {
        if (offset >= ARB_OWNER_STATUS(bus) && offset < ARB_OWNER_STATUS(bus) +
            SPMI_ARB_NUM_EES * OWNER_STATUS_EE_SIZE) {
            hwaddr o = offset - ARB_OWNER_STATUS(bus);

            return spmi_owner_status(s, bus, o / OWNER_STATUS_EE_SIZE,
                                     o % OWNER_STATUS_EE_SIZE / 4);
        }
    }
    switch (offset) {
    case ARB_VERSION:
        return VERSION_7;
    case ARB_FEATURES:
        return s->apids[0];
    case ARB_FEATURES1:
        return s->apids[1];
    case ARB_CNFG(0) + CNFG_MASTER_STATUS:
    case ARB_CNFG(1) + CNFG_MASTER_STATUS:
        return MASTER_STATUS_IDLE;
    default:
        return s->cfg[offset / 4];
    }
}

static void spmi_arb_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    QcomSpmiArbState *s = opaque;

    if (offset >= ARB_OBSERVER &&
        offset < ARB_OBSERVER + SPMI_ARB_NUM_EES * OBSERVER_EE_SIZE) {
        hwaddr o = offset - ARB_OBSERVER;
        unsigned apid = o % OBSERVER_EE_SIZE / OBSERVER_APID_SIZE;

        if (o % OBSERVER_APID_SIZE == CH_CMD) {
            spmi_command(s, &s->ch[1 + o / OBSERVER_EE_SIZE][apid], apid,
                         value);
        }
        return;
    }
    s->cfg[offset / 4] = value;
}

static const MemoryRegionOps spmi_arb_ops = {
    .read = spmi_arb_read,
    .write = spmi_arb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* The frame of a channel also has the interrupts of its peripheral */
static uint64_t spmi_channels_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomSpmiArbState *s = opaque;
    unsigned apid = offset / CHANNEL_SIZE;

    switch (offset % CHANNEL_SIZE) {
    case CH_IRQ_ENABLE:
        return s->periph_irq[apid].enable;
    case CH_IRQ_STATUS:
        return s->periph_irq[apid].status;
    default:
        return spmi_channel_read(&s->ch[0][apid], offset % CHANNEL_SIZE);
    }
}

static void spmi_channels_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    QcomSpmiArbState *s = opaque;
    unsigned apid = offset / CHANNEL_SIZE;
    QcomSpmiChannel *ch = &s->ch[0][apid];

    switch (offset % CHANNEL_SIZE) {
    case CH_CMD:
        spmi_command(s, ch, apid, value);
        break;
    case CH_WDATA0:
        ch->wdata[0] = value;
        break;
    case CH_WDATA1:
        ch->wdata[1] = value;
        break;
    case CH_IRQ_ENABLE:
        s->periph_irq[apid].enable = value & IRQ_ENABLE;
        spmi_update_irqs(s);
        break;
    case CH_IRQ_CLEAR:
        s->periph_irq[apid].status &= ~value;
        spmi_update_irqs(s);
        break;
    }
}

static const MemoryRegionOps spmi_channels_ops = {
    .read = spmi_channels_read,
    .write = spmi_channels_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void spmi_arb_reset(DeviceState *dev)
{
    QcomSpmiArbState *s = QCOM_SPMI_ARB(dev);

    memset(s->cfg, 0, sizeof(s->cfg));
    memset(s->ch, 0, sizeof(s->ch));
    memset(s->periph_irq, 0, sizeof(s->periph_irq));
    spmi_update_irqs(s);
    for (unsigned i = 0; i < ARRAY_SIZE(s->ch); i++) {
        for (unsigned apid = 0; apid < SPMI_ARB_NUM_APIDS; apid++) {
            s->ch[i][apid].status = STATUS_DONE;
        }
    }

    /* The PMICs are not on a qbus which would reset them */
    for (unsigned bus = 0; bus < SPMI_ARB_NUM_BUSES; bus++) {
        for (unsigned sid = 0; sid < SPMI_NUM_SIDS; sid++) {
            if (s->pmic[bus][sid]) {
                device_cold_reset(DEVICE(s->pmic[bus][sid]));
            }
        }
    }
}

static void spmi_arb_realize(DeviceState *dev, Error **errp)
{
    QcomSpmiArbState *s = QCOM_SPMI_ARB(dev);

    if (!s->apids[0] || s->apids[0] > SPMI_ARB_NUM_APIDS ||
        s->apids[1] > SPMI_ARB_NUM_APIDS - s->apids[0]) {
        error_setg(errp, "invalid number of channels");
        return;
    }
    memory_region_init_io(&s->channels, OBJECT(s), &spmi_channels_ops, s,
                          "qcom-spmi-arb.channels",
                          (s->apids[0] + s->apids[1]) * CHANNEL_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->channels);
}

static void spmi_arb_init(Object *obj)
{
    QcomSpmiArbState *s = QCOM_SPMI_ARB(obj);

    memory_region_init_io(&s->iomem, obj, &spmi_arb_ops, s,
                          TYPE_QCOM_SPMI_ARB, ARB_CHANNELS);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (unsigned ee = 0; ee < SPMI_ARB_NUM_EES; ee++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[ee]);
    }
}

static const VMStateDescription vmstate_spmi_channel = {
    .name = "qcom-spmi-arb/channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(status, QcomSpmiChannel),
        VMSTATE_UINT32_ARRAY(wdata, QcomSpmiChannel, 2),
        VMSTATE_UINT32_ARRAY(rdata, QcomSpmiChannel, 2),
        VMSTATE_UINT32(cmd, QcomSpmiChannel),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_spmi_periph_irq = {
    .name = "qcom-spmi-arb/periph-irq",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(enable, QcomSpmiPeriphIrq),
        VMSTATE_UINT32(status, QcomSpmiPeriphIrq),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_spmi_arb = {
    .name = TYPE_QCOM_SPMI_ARB,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(cfg, QcomSpmiArbState, ARB_CHANNELS / 4),
        VMSTATE_STRUCT_2DARRAY(ch, QcomSpmiArbState, 1 + SPMI_ARB_NUM_EES,
                               SPMI_ARB_NUM_APIDS, 1, vmstate_spmi_channel,
                               QcomSpmiChannel),
        VMSTATE_STRUCT_ARRAY(periph_irq, QcomSpmiArbState, SPMI_ARB_NUM_APIDS,
                             1, vmstate_spmi_periph_irq, QcomSpmiPeriphIrq),
        VMSTATE_END_OF_LIST()
    },
};

static const Property spmi_arb_properties[] = {
    DEFINE_PROP_UINT32("num-apids-bus0", QcomSpmiArbState, apids[0], 1024),
    DEFINE_PROP_UINT32("num-apids-bus1", QcomSpmiArbState, apids[1], 0),
};

static void spmi_arb_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm SPMI PMIC arbiter";
    dc->realize = spmi_arb_realize;
    dc->vmsd = &vmstate_spmi_arb;
    /* The PMICs are attached by the board code */
    dc->user_creatable = false;
    device_class_set_legacy_reset(dc, spmi_arb_reset);
    device_class_set_props(dc, spmi_arb_properties);
}

static const TypeInfo spmi_arb_types[] = {
    {
        .name = TYPE_QCOM_SPMI_ARB,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomSpmiArbState),
        .instance_init = spmi_arb_init,
        .class_init = spmi_arb_class_init,
    },
};
DEFINE_TYPES(spmi_arb_types)
