/*
 * Qualcomm RPMh resource state coordinator (RSC)
 *
 * An RSC sends the requests of a subsystem to the shared resources of the
 * SoC: the voltage rails (ARC), the regulators and clock buffers (VRM), and
 * the bandwidth of the interconnects (BCM). Software fills triggered command
 * sets (TCS) with commands and triggers them. Each execution environment has
 * a direct resource voter (DRV), with a register frame and TCSs of its own.
 *
 * This has the register layout of RSC version 2, which is also what the
 * Linux driver (drivers/soc/qcom/rpmh-rsc.c) uses for these.
 *
 * Not implemented: the solver and the sequencer, which send the sleep and the
 * wake sets when the subsystem enters or leaves a low power mode. Their
 * registers hold values only.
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
#include "hw/misc/qcom_rpmh_rsc.h"
#include "migration/vmstate.h"
#include "trace.h"

#define DRV_FRAME_SIZE          0x10000

/* Registers of a DRV */
#define DRV_ID                  0x00
#define DRV_RSC_CONFIG          0x08
#define   CONFIG_SEQ_WORDS_SHIFT 16
#define DRV_PRNT_CHLD_CONFIG    0x0c
#define DRV_STATUS0             0x10
#define   STATUS0_SLEEPING_SHIFT 16
#define   CONFIG_NUM_TCS_BITS   6
#define   CONFIG_NCPT_SHIFT     27

#define DRV_SEQ_MEM             0x600

/* Registers relative to the first TCS; the first three are common to all */
#define TCS_IRQ_ENABLE          0x00
#define TCS_IRQ_STATUS          0x04
#define TCS_IRQ_CLEAR           0x08
#define TCS_WAIT_FOR_CMPL       0x10
#define TCS_CONTROL             0x14
#define   CONTROL_AMC_ENABLE    BIT(16)
#define   CONTROL_AMC_TRIGGER   BIT(24)
#define TCS_STATUS              0x18
#define   STATUS_IDLE           BIT(0)
#define TCS_CMD_ENABLE          0x1c
#define TCS_CMD                 0x30
#define TCS_STRIDE              0x2a0

/* Registers of a command */
#define CMD_MSGID               0x00
#define   MSGID_RESP_REQ        BIT(8)
#define   MSGID_WRITE           BIT(16)
#define CMD_ADDR                0x04
#define CMD_DATA                0x08
#define CMD_STATUS              0x0c
#define   CMD_TRIGGERED         BIT(0)
#define   CMD_ISSUED            BIT(8)
#define   CMD_COMPLETE          BIT(16)
#define CMD_RESP_DATA           0x10
#define CMD_STRIDE              0x14

static uint32_t *tcs_reg(QcomRpmhDrv *d, unsigned tcs, hwaddr reg)
{
    return &d->regs[(d->rsc->tcs_offset + tcs * TCS_STRIDE + reg) / 4];
}

static uint32_t *cmd_reg(QcomRpmhDrv *d, unsigned tcs, unsigned cmd,
                         hwaddr reg)
{
    return tcs_reg(d, tcs, TCS_CMD + cmd * CMD_STRIDE + reg);
}

static void drv_update_irq(QcomRpmhDrv *d)
{
    qemu_set_irq(d->irq, !!(*tcs_reg(d, 0, TCS_IRQ_ENABLE) &
                            *tcs_reg(d, 0, TCS_IRQ_STATUS)));
}

/* Issue the commands which can be issued now, and check for the end */
static void tcs_advance(QcomRpmhDrv *d, unsigned tcs)
{
    QcomRpmhRscState *s = d->rsc;
    uint32_t enable = *tcs_reg(d, tcs, TCS_CMD_ENABLE);
    uint32_t wait = *tcs_reg(d, tcs, TCS_WAIT_FOR_CMPL);

    for (unsigned i = 0; i < s->cmds_per_tcs; i++) {
        uint32_t *status = cmd_reg(d, tcs, i, CMD_STATUS);
        QcomRpmhRequest *req = &d->req[tcs][i];
        uint32_t msgid = *cmd_reg(d, tcs, i, CMD_MSGID);

        if (!(enable & BIT(i))) {
            continue;
        }
        if (!(*status & CMD_ISSUED)) {
            *status |= CMD_TRIGGERED | CMD_ISSUED;
            req->pending = true;
            req->write = msgid & MSGID_WRITE;
            req->addr = *cmd_reg(d, tcs, i, CMD_ADDR);
            req->data = *cmd_reg(d, tcs, i, CMD_DATA);
            trace_qcom_rpmh_rsc_request(DEVICE(s)->canonical_path, req->voter,
                                        tcs, i, req->write ? "write" : "read",
                                        req->addr, req->data);
            QCOM_RPMH_IF_GET_CLASS(s->rpmh)->request(s->rpmh, req);
            if (*tcs_reg(d, tcs, TCS_STATUS) & STATUS_IDLE) {
                /* The last completion has finished the set already */
                return;
            }
        }
        if (!(msgid & MSGID_RESP_REQ)) {
            /* Nothing waits for the response to this command */
            req->pending = false;
        }
        if (req->pending && (wait & BIT(i))) {
            return;
        }
    }
    for (unsigned i = 0; i < s->cmds_per_tcs; i++) {
        if ((enable & BIT(i)) && d->req[tcs][i].pending) {
            return;
        }
    }

    *tcs_reg(d, tcs, TCS_STATUS) |= STATUS_IDLE;
    /*
     * Linux doesn't enable the interrupt of the TCS for its fast path, and
     * would complain if it found that in the status of the others.
     */
    *tcs_reg(d, 0, TCS_IRQ_STATUS) |= BIT(tcs) & *tcs_reg(d, 0, TCS_IRQ_ENABLE);
    trace_qcom_rpmh_rsc_done(DEVICE(s)->canonical_path, d - s->drv, tcs);
    drv_update_irq(d);
}

void qcom_rpmh_complete(QcomRpmhRequest *req, uint32_t data)
{
    QcomRpmhDrv *d = &req->rsc->drv[req->drv];
    uint32_t *status = cmd_reg(d, req->tcs, req->cmd, CMD_STATUS);

    if (!req->pending) {
        return;
    }
    req->pending = false;
    *status |= CMD_COMPLETE;
    if (!req->write) {
        *cmd_reg(d, req->tcs, req->cmd, CMD_RESP_DATA) = data;
    }
    trace_qcom_rpmh_rsc_complete(DEVICE(req->rsc)->canonical_path, req->voter,
                                 req->tcs, req->cmd, data);
    tcs_advance(d, req->tcs);
}

static void tcs_trigger(QcomRpmhDrv *d, unsigned tcs)
{
    if (!(*tcs_reg(d, tcs, TCS_STATUS) & STATUS_IDLE)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: TCS %u triggered while busy\n",
                      DEVICE(d->rsc)->canonical_path, tcs);
        return;
    }
    *tcs_reg(d, tcs, TCS_STATUS) &= ~STATUS_IDLE;
    for (unsigned i = 0; i < d->rsc->cmds_per_tcs; i++) {
        *cmd_reg(d, tcs, i, CMD_STATUS) = 0;
    }
    tcs_advance(d, tcs);
}

void qcom_rpmh_rsc_set_sleep(QcomRpmhRscState *s, unsigned n, bool sleep)
{
    uint32_t *status = &s->drv[n].regs[DRV_STATUS0 / 4];

    *status = deposit32(*status, STATUS0_SLEEPING_SHIFT, 1, sleep);
}

static uint64_t rsc_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomRpmhDrv *d = opaque;

    return d->regs[offset / 4];
}

static void rsc_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomRpmhDrv *d = opaque;
    QcomRpmhRscState *s = d->rsc;
    uint32_t old = d->regs[offset / 4];
    unsigned tcs;
    hwaddr reg;

    if (offset == DRV_ID || offset == DRV_RSC_CONFIG ||
        offset == DRV_PRNT_CHLD_CONFIG) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only register 0x%" HWADDR_PRIx "\n",
                      DEVICE(s)->canonical_path, offset);
        return;
    }
    if (offset < s->tcs_offset) {
        d->regs[offset / 4] = value;
        return;
    }

    switch (offset - s->tcs_offset) {
    case TCS_IRQ_ENABLE:
        d->regs[offset / 4] = value;
        drv_update_irq(d);
        return;
    case TCS_IRQ_STATUS:
        return;
    case TCS_IRQ_CLEAR:
        *tcs_reg(d, 0, TCS_IRQ_STATUS) &= ~value;
        drv_update_irq(d);
        return;
    }

    tcs = (offset - s->tcs_offset) / TCS_STRIDE;
    reg = (offset - s->tcs_offset) % TCS_STRIDE;
    if (tcs >= s->num_tcs[d - s->drv]) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: access to TCS %u of %u\n",
                      DEVICE(s)->canonical_path, tcs,
                      s->num_tcs[d - s->drv]);
        return;
    }
    if (reg == TCS_STATUS ||
        (reg >= TCS_CMD &&
         ((reg - TCS_CMD) % CMD_STRIDE == CMD_STATUS ||
          (reg - TCS_CMD) % CMD_STRIDE == CMD_RESP_DATA))) {
        return;
    }
    d->regs[offset / 4] = value;
    if (reg == TCS_CONTROL && (value & CONTROL_AMC_ENABLE) &&
        (value & CONTROL_AMC_TRIGGER) && !(old & CONTROL_AMC_TRIGGER)) {
        tcs_trigger(d, tcs);
    }
}

static const MemoryRegionOps rsc_ops = {
    .read = rsc_read,
    .write = rsc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

static void rsc_reset_hold(Object *obj, ResetType type)
{
    QcomRpmhRscState *s = QCOM_RPMH_RSC(obj);
    uint32_t config = s->cmds_per_tcs << CONFIG_NCPT_SHIFT;

    for (unsigned n = 0; n < s->num_drvs; n++) {
        config |= s->num_tcs[n] << (n * CONFIG_NUM_TCS_BITS);
    }
    for (unsigned n = 0; n < s->num_drvs; n++) {
        QcomRpmhDrv *d = &s->drv[n];

        memset(d->regs, 0, sizeof(d->regs));
        d->regs[DRV_ID / 4] = s->version;
        d->regs[DRV_RSC_CONFIG / 4] = s->seq_words << CONFIG_SEQ_WORDS_SHIFT;
        d->regs[DRV_PRNT_CHLD_CONFIG / 4] = config;
        for (unsigned tcs = 0; tcs < s->num_tcs[n]; tcs++) {
            *tcs_reg(d, tcs, TCS_STATUS) = STATUS_IDLE;
            for (unsigned i = 0; i < s->cmds_per_tcs; i++) {
                d->req[tcs][i].pending = false;
            }
        }
        qemu_set_irq(d->irq, 0);
    }
}

static void rsc_realize(DeviceState *dev, Error **errp)
{
    QcomRpmhRscState *s = QCOM_RPMH_RSC(dev);

    if (!s->rpmh) {
        error_setg(errp, "rpmh property was not set");
        return;
    }
    if (!s->num_drvs || s->num_drvs > RSC_MAX_DRVS ||
        !s->cmds_per_tcs || s->cmds_per_tcs > RSC_MAX_CMDS) {
        error_setg(errp, "invalid number of DRVs or commands");
        return;
    }
    if (s->seq_words > UINT8_MAX ||
        DRV_SEQ_MEM + s->seq_words * 4 > s->tcs_offset) {
        error_setg(errp, "invalid size of the sequencer memory");
        return;
    }
    for (unsigned n = 0; n < s->num_drvs; n++) {
        QcomRpmhDrv *d = &s->drv[n];

        if (s->num_tcs[n] > RSC_MAX_TCS ||
            s->tcs_offset + s->num_tcs[n] * TCS_STRIDE > DRV_FRAME_SIZE) {
            error_setg(errp, "invalid number of TCSs");
            return;
        }
        d->rsc = s;
        for (unsigned tcs = 0; tcs < s->num_tcs[n]; tcs++) {
            for (unsigned i = 0; i < s->cmds_per_tcs; i++) {
                QcomRpmhRequest *req = &d->req[tcs][i];

                req->rsc = s;
                req->drv = n;
                req->tcs = tcs;
                req->cmd = i;
                req->voter = s->first_voter + n;
            }
        }
        memory_region_init_io(&d->iomem, OBJECT(dev), &rsc_ops, d,
                              TYPE_QCOM_RPMH_RSC, DRV_FRAME_SIZE);
        sysbus_init_mmio(SYS_BUS_DEVICE(dev), &d->iomem);
        sysbus_init_irq(SYS_BUS_DEVICE(dev), &d->irq);
    }
}

static void rsc_finalize(Object *obj)
{
    g_free(QCOM_RPMH_RSC(obj)->num_tcs);
}

static const VMStateDescription vmstate_rsc_drv = {
    .name = "qcom-rpmh-rsc/drv",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomRpmhDrv, RSC_NUM_REGS),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_rsc = {
    .name = TYPE_QCOM_RPMH_RSC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(drv, QcomRpmhRscState, RSC_MAX_DRVS, 1,
                             vmstate_rsc_drv, QcomRpmhDrv),
        VMSTATE_END_OF_LIST()
    },
};

static const Property rsc_properties[] = {
    DEFINE_PROP_LINK("rpmh", QcomRpmhRscState, rpmh, TYPE_QCOM_RPMH_IF,
                     QcomRpmhIf *),
    DEFINE_PROP_UINT32("version", QcomRpmhRscState, version, 0x00020700),
    DEFINE_PROP_UINT32("tcs-offset", QcomRpmhRscState, tcs_offset, 0xd00),
    DEFINE_PROP_UINT32("cmds-per-tcs", QcomRpmhRscState, cmds_per_tcs, 16),
    DEFINE_PROP_UINT32("seq-words", QcomRpmhRscState, seq_words, 64),
    DEFINE_PROP_UINT32("first-voter", QcomRpmhRscState, first_voter, 0),
    DEFINE_PROP_ARRAY("num-tcs", QcomRpmhRscState, num_drvs, num_tcs,
                      qdev_prop_uint32, uint32_t),
};

static void rsc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm RPMh resource state coordinator";
    dc->realize = rsc_realize;
    dc->vmsd = &vmstate_rsc;
    rc->phases.hold = rsc_reset_hold;
    device_class_set_props(dc, rsc_properties);
}

static const TypeInfo rsc_types[] = {
    {
        .name = TYPE_QCOM_RPMH_IF,
        .parent = TYPE_INTERFACE,
        .class_size = sizeof(QcomRpmhIfClass),
    },
    {
        .name = TYPE_QCOM_RPMH_RSC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomRpmhRscState),
        .instance_finalize = rsc_finalize,
        .class_init = rsc_class_init,
    },
};
DEFINE_TYPES(rsc_types)
