/*
 * Qualcomm inter-processor communication controller (IPCC)
 *
 * Doorbells between the processors of a chip. Each of them, called a client,
 * has a frame of registers to signal others and to find out who has signalled
 * it. A signal is identified by the other client and a number.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/misc/qcom_ipcc.h"
#include "migration/vmstate.h"
#include "trace.h"

#define IPCC_CONFIG             0x08
#define   CONFIG_CLEAR_ON_READ  BIT(0)
#define IPCC_SEND_ID            0x0c
#define IPCC_RECV_ID            0x10
#define IPCC_SIGNAL_ENABLE      0x14
#define IPCC_SIGNAL_DISABLE     0x18
#define IPCC_SIGNAL_CLEAR       0x1c
#define IPCC_CLIENT_CLEAR       0x38

#define NUM_SIGNALS             32

static uint32_t ipcc_next(QcomIpccState *s, unsigned client)
{
    unsigned first = client * QCOM_IPCC_NUM_CLIENTS;

    for (unsigned from = 0; from < QCOM_IPCC_NUM_CLIENTS; from++) {
        uint32_t active = s->pending[first + from] & s->enabled[first + from];

        if (active) {
            return QCOM_IPCC_ID(from, ctz32(active));
        }
    }
    return QCOM_IPCC_NONE;
}

static void ipcc_update(QcomIpccState *s, unsigned client)
{
    qemu_set_irq(s->irq[client], ipcc_next(s, client) != QCOM_IPCC_NONE);
}

/* Set or clear a signal of a client */
static void ipcc_set(QcomIpccState *s, uint32_t *signals, unsigned client,
                     uint32_t id, bool set)
{
    unsigned from = id >> 16, signal = id & 0xffff;

    if (from >= QCOM_IPCC_NUM_CLIENTS || signal >= NUM_SIGNALS) {
        qemu_log_mask(LOG_GUEST_ERROR, "ipcc: client %u has no signal 0x%x\n",
                      client, id);
        return;
    }
    signals += client * QCOM_IPCC_NUM_CLIENTS + from;
    *signals = deposit32(*signals, signal, 1, set);
    ipcc_update(s, client);
}

void qcom_ipcc_send(QcomIpccState *s, unsigned from, uint32_t id)
{
    unsigned to = id >> 16;

    trace_qcom_ipcc_send(from, to, id & 0xffff);
    if (to >= QCOM_IPCC_NUM_CLIENTS) {
        qemu_log_mask(LOG_GUEST_ERROR, "ipcc: no client %u\n", to);
        return;
    }
    ipcc_set(s, s->pending, to, QCOM_IPCC_ID(from, id & 0xffff), true);
}

void qcom_ipcc_enable(QcomIpccState *s, unsigned client, uint32_t id)
{
    ipcc_set(s, s->enabled, client, id, true);
}

uint32_t qcom_ipcc_receive(QcomIpccState *s, unsigned client)
{
    uint32_t id = ipcc_next(s, client);

    if (id != QCOM_IPCC_NONE) {
        ipcc_set(s, s->pending, client, id, false);
    }
    return id;
}

static uint64_t ipcc_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomIpccState *s = opaque;
    unsigned client = offset / QCOM_IPCC_FRAME_SIZE;

    switch (offset % QCOM_IPCC_FRAME_SIZE) {
    case IPCC_CONFIG:
        return s->config[client];
    case IPCC_RECV_ID:
        return s->config[client] & CONFIG_CLEAR_ON_READ ?
               qcom_ipcc_receive(s, client) : ipcc_next(s, client);
    default:
        qemu_log_mask(LOG_UNIMP, "ipcc: read of 0x%" HWADDR_PRIx "\n", offset);
        return 0;
    }
}

static void ipcc_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomIpccState *s = opaque;
    unsigned client = offset / QCOM_IPCC_FRAME_SIZE;

    switch (offset % QCOM_IPCC_FRAME_SIZE) {
    case IPCC_CONFIG:
        s->config[client] = value & CONFIG_CLEAR_ON_READ;
        break;
    case IPCC_SEND_ID:
        qcom_ipcc_send(s, client, value);
        break;
    case IPCC_SIGNAL_ENABLE:
        ipcc_set(s, s->enabled, client, value, true);
        break;
    case IPCC_SIGNAL_DISABLE:
        ipcc_set(s, s->enabled, client, value, false);
        break;
    case IPCC_SIGNAL_CLEAR:
        ipcc_set(s, s->pending, client, value, false);
        break;
    case IPCC_CLIENT_CLEAR:
        if (value & 1) {
            memset(s->pending + client * QCOM_IPCC_NUM_CLIENTS, 0,
                   QCOM_IPCC_NUM_CLIENTS * sizeof(*s->pending));
            ipcc_update(s, client);
        }
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "ipcc: write of 0x%" HWADDR_PRIx "\n", offset);
        break;
    }
}

static const MemoryRegionOps ipcc_ops = {
    .read = ipcc_read,
    .write = ipcc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void ipcc_reset_enter(Object *obj, ResetType type)
{
    QcomIpccState *s = QCOM_IPCC(obj);

    memset(s->config, 0, sizeof(s->config));
    memset(s->pending, 0, sizeof(s->pending));
    memset(s->enabled, 0, sizeof(s->enabled));
}

static void ipcc_reset_hold(Object *obj, ResetType type)
{
    QcomIpccState *s = QCOM_IPCC(obj);

    for (int i = 0; i < QCOM_IPCC_NUM_CLIENTS; i++) {
        qemu_set_irq(s->irq[i], 0);
    }
}

static void ipcc_init(Object *obj)
{
    QcomIpccState *s = QCOM_IPCC(obj);

    memory_region_init_io(&s->iomem, obj, &ipcc_ops, s, TYPE_QCOM_IPCC,
                          QCOM_IPCC_NUM_CLIENTS * QCOM_IPCC_FRAME_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    for (int i = 0; i < QCOM_IPCC_NUM_CLIENTS; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq[i]);
    }
}

static const VMStateDescription vmstate_ipcc = {
    .name = TYPE_QCOM_IPCC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(config, QcomIpccState, QCOM_IPCC_NUM_CLIENTS),
        VMSTATE_UINT32_ARRAY(pending, QcomIpccState,
                             QCOM_IPCC_NUM_CLIENTS * QCOM_IPCC_NUM_CLIENTS),
        VMSTATE_UINT32_ARRAY(enabled, QcomIpccState,
                             QCOM_IPCC_NUM_CLIENTS * QCOM_IPCC_NUM_CLIENTS),
        VMSTATE_END_OF_LIST()
    },
};

static void ipcc_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm inter-processor communication controller";
    dc->vmsd = &vmstate_ipcc;
    rc->phases.enter = ipcc_reset_enter;
    rc->phases.hold = ipcc_reset_hold;
}

static const TypeInfo ipcc_types[] = {
    {
        .name = TYPE_QCOM_IPCC,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomIpccState),
        .instance_init = ipcc_init,
        .class_init = ipcc_class_init,
    },
};
DEFINE_TYPES(ipcc_types)
