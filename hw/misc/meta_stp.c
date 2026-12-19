/*
 * The microcontroller's side of Meta's "STP" link over SPI
 *
 * The SoC is the controller of the SPI bus and has 32 channels to a
 * microcontroller. Both sides transfer packets of 256 bytes at the same time,
 * and the SoC starts a transaction only while the microcontroller asks for
 * one. A packet is a header of 8 bytes and up to 248 bytes of data:
 *
 *  0  CRC-16 of the rest of the header and of the data
 *  2  bits 2:0: kind of packet, bits 7:3: channel
 *  3  length of the data
 *  4  one bit per channel: the sender has room for more data from it
 *
 * The protocol is that of the "stp" driver in the kernel which Meta publishes.
 * The chip select is not looked at, as the bus has one device only.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/crc-ccitt.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/misc/meta_stp.h"
#include "migration/vmstate.h"
#include "trace.h"

#define HEADER_SIZE             8
#define MAX_DATA                (META_STP_PACKET - HEADER_SIZE)

enum {
    PACKET_EMPTY = 0,
    PACKET_NOTIFICATION = 3,
    PACKET_INIT = 5,
    PACKET_DATA = 6,
};

#define NOTIFY_CONNECTED        0x00c08ec1
#define NOTIFY_DISCONNECTED     0xd1c08ec1

#define FIFO_SIZE               8192
/* Assumed: the time until the boot loader is up, and to set up a transfer */
#define BOOT_NS                 (20 * SCALE_MS)
#define TURNAROUND_NS           (50 * SCALE_US)

static uint16_t stp_crc(const uint8_t *packet)
{
    return crc_ccitt(0xffff, packet + 2, HEADER_SIZE - 2 + packet[3]);
}

/* The channels from which the microcontroller takes data */
static uint32_t stp_ready(MetaStpState *s)
{
    return s->connected;
}

/* The channels with data which can go now */
static uint32_t stp_sendable(MetaStpState *s)
{
    uint32_t channels = 0;

    for (uint32_t m = s->connected & s->soc_ready & ~s->announce; m;
         m &= m - 1) {
        unsigned ch = ctz32(m);

        if (!fifo8_is_empty(&s->out[ch])) {
            channels |= BIT(ch);
        }
    }
    return channels;
}

static void stp_set_request(MetaStpState *s, bool request)
{
    if (s->requesting != request) {
        s->requesting = request;
        qemu_set_irq(s->request, !request);
    }
}

/* Ask for a transaction if there is a reason for one */
static void stp_update(MetaStpState *s)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!s->running || s->requesting || s->pos) {
        return;
    }
    if (!s->online || s->soc_has_data || s->announce ||
        stp_ready(s) != s->sent_ready) {
        stp_set_request(s, true);
    } else if (stp_sendable(s)) {
        if (now >= s->flush_at) {
            stp_set_request(s, true);
        } else {
            timer_mod(s->timer, s->flush_at);
        }
    }
}

static void stp_timer(void *opaque)
{
    MetaStpState *s = opaque;

    if (!s->running && !META_STP_GET_CLASS(s)->boot(s)) {
        return;
    }
    s->running = true;
    stp_update(s);
}

void meta_stp_start(MetaStpState *s)
{
    s->running = true;
    stp_update(s);
}

static void stp_update_soon(MetaStpState *s)
{
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + TURNAROUND_NS);
}

bool meta_stp_send(MetaStpState *s, unsigned channel,
                   const void *data, size_t len, int64_t delay_ns)
{
    Fifo8 *fifo = &s->out[channel];
    int64_t at = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);

    if (!meta_stp_connected(s, channel) || fifo8_num_free(fifo) < len) {
        return false;
    }
    fifo8_push_all(fifo, data, len);
    if (fifo8_num_used(fifo) < FIFO_SIZE / 2) {
        at += delay_ns;
    }
    s->flush_at = MIN(s->flush_at, at);
    stp_update(s);
    return true;
}

static void stp_disconnect(MetaStpState *s, unsigned channel)
{
    fifo8_reset(&s->out[channel]);
    if (s->connected & BIT(channel)) {
        s->connected &= ~BIT(channel);
        META_STP_GET_CLASS(s)->connect(s, channel, false);
    }
}

static void stp_disconnect_all(MetaStpState *s)
{
    for (unsigned i = 0; i < META_STP_CHANNELS; i++) {
        stp_disconnect(s, i);
    }
    s->soc_ready = 0;
    s->sent_ready = 0;
    s->announce = 0;
}

/* Make the packet to send before knowing the one which comes in */
static void stp_prepare(MetaStpState *s)
{
    uint32_t sendable = stp_sendable(s);
    unsigned kind = PACKET_EMPTY, channel = 0, len = 0;

    memset(s->tx, 0, sizeof(s->tx));
    if (!s->online) {
        kind = PACKET_INIT;
    } else if (s->announce) {
        channel = ctz32(s->announce);
        s->announce &= ~BIT(channel);
        kind = PACKET_NOTIFICATION;
        len = 4;
        stl_le_p(&s->tx[HEADER_SIZE], NOTIFY_CONNECTED);
    } else if (sendable) {
        uint32_t later = sendable & ~MAKE_64BIT_MASK(0, s->last_channel + 1);

        /* Take turns */
        channel = ctz32(later ? later : sendable);
        s->last_channel = channel;
        kind = PACKET_DATA;
        len = MIN(fifo8_num_used(&s->out[channel]), MAX_DATA);
        fifo8_pop_buf(&s->out[channel], &s->tx[HEADER_SIZE], len);
    }
    s->tx[2] = channel << 3 | kind;
    s->tx[3] = len;
    s->sent_ready = stp_ready(s);
    stl_le_p(&s->tx[4], s->sent_ready);
    stw_le_p(&s->tx[0], stp_crc(s->tx));
    if (!stp_sendable(s)) {
        s->flush_at = INT64_MAX;
    }
}

static void stp_notified(MetaStpState *s, unsigned channel, uint32_t what)
{
    MetaStpClass *c = META_STP_GET_CLASS(s);

    trace_meta_stp_notified(channel, what);
    if (!(c->channels & BIT(channel))) {
        return;
    }
    switch (what) {
    case NOTIFY_CONNECTED:
        stp_disconnect(s, channel);
        s->connected |= BIT(channel);
        c->connect(s, channel, true);
        break;
    case NOTIFY_DISCONNECTED:
        stp_disconnect(s, channel);
        break;
    default:
        break;
    }
}

static void stp_process(MetaStpState *s)
{
    unsigned kind = extract8(s->rx[2], 0, 3);
    unsigned channel = extract8(s->rx[2], 3, 5);
    unsigned len = s->rx[3];

    trace_meta_stp_packets(s->rx[2], len, ldl_le_p(&s->rx[4]),
                           s->tx[2], s->tx[3], ldl_le_p(&s->tx[4]));
    if (!s->online) {
        /* The SoC leaves the CRC out of these packets */
        if (kind == PACKET_INIT) {
            stp_disconnect_all(s);
            s->online = true;
            s->announce = META_STP_GET_CLASS(s)->channels;
        }
        return;
    }
    if (kind == PACKET_INIT || len > MAX_DATA ||
        lduw_le_p(&s->rx[0]) != stp_crc(s->rx)) {
        trace_meta_stp_restart(s->rx[2], len);
        stp_disconnect_all(s);
        s->online = false;
        return;
    }
    s->soc_ready = ldl_le_p(&s->rx[4]);
    if (kind == PACKET_NOTIFICATION && len == 4) {
        stp_notified(s, channel, ldl_le_p(&s->rx[HEADER_SIZE]));
    } else if (kind == PACKET_DATA && (s->connected & BIT(channel))) {
        META_STP_GET_CLASS(s)->receive(s, channel, &s->rx[HEADER_SIZE], len);
    }
}

static uint32_t stp_transfer(SSIPeripheral *dev, uint32_t val)
{
    MetaStpState *s = META_STP(dev);
    uint32_t ret;

    if (!s->running) {
        return 0;
    }
    if (s->pos == 0) {
        stp_set_request(s, false);
        stp_prepare(s);
    }
    ret = s->tx[s->pos];
    s->rx[s->pos++] = val;
    if (s->pos == META_STP_PACKET) {
        stp_process(s);
        s->pos = 0;
        stp_update_soon(s);
    }
    return ret;
}

static void stp_set_soc_has_data(void *opaque, int n, int level)
{
    MetaStpState *s = META_STP(opaque);
    bool has_data = !level;

    if (s->soc_has_data != has_data) {
        s->soc_has_data = has_data;
        if (has_data && s->running && !s->requesting && !s->pos) {
            stp_update_soon(s);
        }
    }
}

static void stp_stop(MetaStpState *s)
{
    stp_disconnect_all(s);
    s->pos = 0;
    s->running = false;
    s->online = false;
    s->last_channel = 0;
    s->flush_at = INT64_MAX;
    s->requesting = false;
    timer_del(s->timer);
}

static void stp_idle_lines(MetaStpState *s)
{
    qemu_irq_raise(s->request);
    META_STP_GET_CLASS(s)->reset(s);
}

static void stp_boot(MetaStpState *s)
{
    timer_mod(s->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + BOOT_NS);
}

static void stp_set_reset(void *opaque, int n, int level)
{
    MetaStpState *s = META_STP(opaque);

    if (s->in_reset != !!level) {
        s->in_reset = level;
        if (level) {
            stp_stop(s);
            stp_idle_lines(s);
        } else {
            stp_boot(s);
        }
    }
}

static void stp_reset_enter(Object *obj, ResetType type)
{
    MetaStpState *s = META_STP(obj);
    MetaStpClass *c = META_STP_GET_CLASS(s);

    if (c->parent_phases.enter) {
        c->parent_phases.enter(obj, type);
    }
    s->in_reset = false;
    s->soc_has_data = false;
    stp_stop(s);
}

static void stp_reset_hold(Object *obj, ResetType type)
{
    MetaStpState *s = META_STP(obj);
    MetaStpClass *c = META_STP_GET_CLASS(s);

    if (c->parent_phases.hold) {
        c->parent_phases.hold(obj, type);
    }
    stp_idle_lines(s);
}

static void stp_reset_exit(Object *obj, ResetType type)
{
    MetaStpState *s = META_STP(obj);
    MetaStpClass *c = META_STP_GET_CLASS(s);

    if (c->parent_phases.exit) {
        c->parent_phases.exit(obj, type);
    }
    if (!s->in_reset) {
        stp_boot(s);
    }
}

static void stp_init(Object *obj)
{
    MetaStpState *s = META_STP(obj);
    DeviceState *dev = DEVICE(obj);

    for (unsigned i = 0; i < META_STP_CHANNELS; i++) {
        fifo8_create(&s->out[i], FIFO_SIZE);
    }
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, stp_timer, s);
    qdev_init_gpio_out(dev, &s->request, 1);
    qdev_init_gpio_in(dev, stp_set_soc_has_data, 1);
    qdev_init_gpio_in_named(dev, stp_set_reset, "reset", 1);
}

static void stp_finalize(Object *obj)
{
    MetaStpState *s = META_STP(obj);

    for (unsigned i = 0; i < META_STP_CHANNELS; i++) {
        fifo8_destroy(&s->out[i]);
    }
    timer_free(s->timer);
}

static void stp_realize(SSIPeripheral *dev, Error **errp)
{
}

const VMStateDescription vmstate_meta_stp = {
    .name = TYPE_META_STP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_SSI_PERIPHERAL(parent_obj, MetaStpState),
        VMSTATE_TIMER_PTR(timer, MetaStpState),
        VMSTATE_BUFFER(tx, MetaStpState),
        VMSTATE_BUFFER(rx, MetaStpState),
        VMSTATE_UINT32(pos, MetaStpState),
        VMSTATE_BOOL(in_reset, MetaStpState),
        VMSTATE_BOOL(running, MetaStpState),
        VMSTATE_BOOL(online, MetaStpState),
        VMSTATE_BOOL(requesting, MetaStpState),
        VMSTATE_BOOL(soc_has_data, MetaStpState),
        VMSTATE_UINT32(announce, MetaStpState),
        VMSTATE_UINT32(connected, MetaStpState),
        VMSTATE_UINT32(soc_ready, MetaStpState),
        VMSTATE_UINT32(sent_ready, MetaStpState),
        VMSTATE_UINT8(last_channel, MetaStpState),
        VMSTATE_INT64(flush_at, MetaStpState),
        VMSTATE_STRUCT_ARRAY(out, MetaStpState, META_STP_CHANNELS, 1,
                             vmstate_fifo8, Fifo8),
        VMSTATE_END_OF_LIST()
    },
};

static void stp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    MetaStpClass *c = META_STP_CLASS(klass);
    SSIPeripheralClass *ssc = SSI_PERIPHERAL_CLASS(klass);

    ssc->realize = stp_realize;
    ssc->transfer = stp_transfer;
    ssc->cs_polarity = SSI_CS_NONE;
    resettable_class_set_parent_phases(RESETTABLE_CLASS(klass),
                                       stp_reset_enter, stp_reset_hold,
                                       stp_reset_exit, &c->parent_phases);
    dc->vmsd = &vmstate_meta_stp;
}

static const TypeInfo stp_types[] = {
    {
        .name = TYPE_META_STP,
        .parent = TYPE_SSI_PERIPHERAL,
        .instance_size = sizeof(MetaStpState),
        .instance_init = stp_init,
        .instance_finalize = stp_finalize,
        .class_size = sizeof(MetaStpClass),
        .class_init = stp_class_init,
        .abstract = true,
    },
};
DEFINE_TYPES(stp_types)
