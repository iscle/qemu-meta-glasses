/*
 * Qualcomm G-Link: channels between processors through shared memory, for
 * models of the remote processors
 *
 * There is a ring for each direction. Named channels share it. A message needs
 * a buffer ("intent") which its receiver has offered before. The format is from
 * Linux (drivers/rpmsg/qcom_glink_native.c and qcom_glink_smem.c).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "hw/misc/qcom_glink.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "trace.h"

/* Items in the shared memory */
#define ITEM_DESCRIPTOR         478
#define   DESCRIPTOR_SIZE       32
#define   RX_TAIL               0
#define   RX_HEAD               4
#define   TX_TAIL               8
#define   TX_HEAD               12
#define ITEM_RX_FIFO            479
#define ITEM_TX_FIFO            480
#define   FIFO_SIZE             (16 * KiB)
#define   FIFO_MIN_SIZE         64
/* Never fill a ring entirely */
#define FIFO_RESERVE            16

enum {
    CMD_VERSION = 0,
    CMD_VERSION_ACK = 1,
    CMD_OPEN = 2,
    CMD_CLOSE = 3,
    CMD_OPEN_ACK = 4,
    CMD_INTENT = 5,
    CMD_RX_DONE = 6,
    CMD_RX_INTENT_REQ = 7,
    CMD_RX_INTENT_REQ_ACK = 8,
    CMD_TX_DATA = 9,
    CMD_CLOSE_ACK = 11,
    CMD_TX_DATA_CONT = 12,
    CMD_READ_NOTIF = 13,
    CMD_RX_DONE_W_REUSE = 14,
    CMD_SIGNALS = 15,
};
#define HEADER_SIZE             8
#define DATA_HEADER_SIZE        16
#define VERSION                 1
#define FEATURE_INTENT_REUSE    BIT(0)

#define MAX_CHUNK               (4 * KiB)
#define MAX_MESSAGE             (64 * KiB)
#define OUT_SIZE                (256 * KiB)
#define RETRY_US                100

enum { INTENT_NONE, INTENT_FREE, INTENT_BUSY };

/* Channels have the number of the service plus this */
#define FIRST_ID                1

static void fifo_rw(uint32_t fifo, uint32_t size, uint32_t pos, uint8_t *data,
                    uint32_t len, bool write)
{
    uint32_t first;

    pos %= size;
    first = MIN(len, size - pos);
    address_space_rw(&address_space_memory, fifo + pos, MEMTXATTRS_UNSPECIFIED,
                     data, first, write);
    address_space_rw(&address_space_memory, fifo, MEMTXATTRS_UNSPECIFIED,
                     data + first, len - first, write);
}

/* Move messages to the shared memory as long as they fit */
static void glink_flush(QcomGlink *s)
{
    uint32_t desc_size = DESCRIPTOR_SIZE, size = FIFO_MIN_SIZE;
    uint32_t desc = qcom_smem_get(&s->smem, ITEM_DESCRIPTOR, &desc_size);
    uint32_t fifo = qcom_smem_get(&s->smem, ITEM_TX_FIFO, &size);
    uint32_t head, old_head, tail;

    if (!desc || !fifo || fifo8_is_empty(&s->out)) {
        return;
    }
    head = old_head = qcom_smem_ldl(desc + TX_HEAD);
    tail = qcom_smem_ldl(desc + TX_TAIL);
    if (head >= size || tail >= size) {
        return;
    }
    while (!fifo8_is_empty(&s->out)) {
        uint32_t space = size - 1 - (head + size - tail) % size, len;
        g_autofree uint8_t *data = NULL;
        uint8_t prefix[4];

        fifo8_peek_buf(&s->out, prefix, sizeof(prefix));
        len = ldl_le_p(prefix);
        if (len + FIFO_RESERVE > space) {
            timer_mod(&s->retry_timer, qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) +
                                       RETRY_US);
            break;
        }
        fifo8_drop(&s->out, sizeof(prefix));
        data = g_malloc(len);
        fifo8_pop_buf(&s->out, data, len);
        fifo_rw(fifo, size, head, data, len, true);
        head = (head + len) % size;
    }
    if (head != old_head) {
        /* The data must be visible before its position */
        smp_wmb();
        qcom_smem_stl(desc + TX_HEAD, head);
        s->doorbell(s->opaque);
    }
}

static void glink_retry(void *opaque)
{
    glink_flush(opaque);
}

static void glink_command(QcomGlink *s, unsigned cmd, uint16_t param1,
                          uint32_t param2, const void *data, uint32_t len)
{
    const uint8_t zeros[8] = { };
    uint32_t padding = ROUND_UP(len, 8) - len;
    uint8_t header[4 + HEADER_SIZE];

    trace_qcom_glink_out(s->smem.host, cmd, param1, param2, len);
    if (fifo8_num_free(&s->out) < sizeof(header) + len + padding) {
        qemu_log_mask(LOG_GUEST_ERROR, "glink: host %u doesn't take messages\n",
                      s->smem.host);
        return;
    }
    stl_le_p(header, HEADER_SIZE + len + padding);
    stw_le_p(header + 4, cmd);
    stw_le_p(header + 6, param1);
    stl_le_p(header + 8, param2);
    fifo8_push_all(&s->out, header, sizeof(header));
    if (len) {
        fifo8_push_all(&s->out, data, len);
        fifo8_push_all(&s->out, zeros, padding);
    }
}

static void glink_offer_intent(QcomGlink *s, unsigned n, uint32_t size)
{
    uint8_t intent[8];

    stl_le_p(intent, size);
    stl_le_p(intent + 4, ++s->channel[n].next_intent);
    glink_command(s, CMD_INTENT, FIRST_ID + n, 1, intent, sizeof(intent));
}

/* The smallest buffer of the other side for a message, or NULL */
static QcomGlinkIntent *glink_find_intent(QcomGlinkChannel *c, uint32_t len)
{
    QcomGlinkIntent *best = NULL;

    for (unsigned i = 0; i < QCOM_GLINK_INTENTS; i++) {
        QcomGlinkIntent *intent = &c->intent[i];

        if (intent->state == INTENT_FREE && intent->size >= len &&
            (!best || intent->size < best->size)) {
            best = intent;
        }
    }
    return best;
}

static void glink_send_queue(QcomGlink *s, unsigned n)
{
    QcomGlinkChannel *c = &s->channel[n];

    while (c->open && !fifo8_is_empty(&c->queue)) {
        g_autofree uint8_t *data = NULL;
        QcomGlinkIntent *intent;
        uint8_t prefix[4];
        uint32_t len;

        fifo8_peek_buf(&c->queue, prefix, sizeof(prefix));
        len = ldl_le_p(prefix);
        intent = glink_find_intent(c, len);
        if (!intent) {
            if (!c->intent_requested) {
                c->intent_requested = true;
                glink_command(s, CMD_RX_INTENT_REQ, FIRST_ID + n, len, NULL, 0);
            }
            return;
        }
        intent->state = INTENT_BUSY;
        fifo8_drop(&c->queue, sizeof(prefix));
        data = g_malloc(DATA_HEADER_SIZE - HEADER_SIZE + len);
        fifo8_pop_buf(&c->queue, data + 8, len);
        for (uint32_t pos = 0; pos < len || !pos; pos += MAX_CHUNK) {
            uint32_t chunk = MIN(len - pos, MAX_CHUNK);

            /* The header goes over data which was sent already */
            stl_le_p(data + pos, chunk);
            stl_le_p(data + pos + 4, len - pos - chunk);
            glink_command(s, pos ? CMD_TX_DATA_CONT : CMD_TX_DATA, FIRST_ID + n,
                          intent->id, data + pos, 8 + chunk);
        }
    }
}

void qcom_glink_send(QcomGlink *s, unsigned service, const void *data,
                     size_t len)
{
    QcomGlinkChannel *c = &s->channel[service];
    uint8_t prefix[4];

    if (!c->open) {
        return;
    }
    if (fifo8_num_free(&c->queue) < sizeof(prefix) + len) {
        qemu_log_mask(LOG_GUEST_ERROR, "glink: channel %s doesn't take "
                      "messages\n", s->services[service].name);
        return;
    }
    stl_le_p(prefix, len);
    fifo8_push_all(&c->queue, prefix, sizeof(prefix));
    fifo8_push_all(&c->queue, data, len);
    glink_send_queue(s, service);
    glink_flush(s);
}

static void channel_reset(QcomGlinkChannel *c)
{
    c->open = false;
    c->remote_id = 0;
    c->next_intent = 0;
    c->intent_requested = false;
    memset(c->intent, 0, sizeof(c->intent));
    fifo8_reset(&c->queue);
    fifo8_reset(&c->partial);
}

static void glink_open(QcomGlink *s, uint32_t id, const char *name)
{
    for (unsigned n = 0; n < s->num_services; n++) {
        QcomGlinkChannel *c = &s->channel[n];
        const QcomGlinkService *service = &s->services[n];

        if (strcmp(name, service->name)) {
            continue;
        }
        trace_qcom_glink_open(s->smem.host, name, id);
        channel_reset(c);
        c->open = true;
        c->remote_id = id;
        glink_command(s, CMD_OPEN_ACK, id, 0, NULL, 0);
        for (unsigned i = 0; i < service->num_intents; i++) {
            glink_offer_intent(s, n, service->intent_size);
        }
        return;
    }
    qemu_log_mask(LOG_UNIMP, "glink: host %u has no channel %s\n",
                  s->smem.host, name);
}

static void glink_add_intent(QcomGlinkChannel *c, uint32_t size, uint32_t id)
{
    for (unsigned i = 0; i < QCOM_GLINK_INTENTS; i++) {
        if (c->intent[i].state == INTENT_NONE) {
            c->intent[i] = (QcomGlinkIntent) { id, size, INTENT_FREE };
            c->intent_requested = false;
            return;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "glink: too many buffers\n");
}

static void glink_rx_done(QcomGlinkChannel *c, uint32_t id, bool reuse)
{
    for (unsigned i = 0; i < QCOM_GLINK_INTENTS; i++) {
        if (c->intent[i].state == INTENT_BUSY && c->intent[i].id == id) {
            c->intent[i].state = reuse ? INTENT_FREE : INTENT_NONE;
            return;
        }
    }
}

static void glink_receive_data(QcomGlink *s, unsigned n, uint32_t intent,
                               const uint8_t *data, uint32_t len, uint32_t left)
{
    QcomGlinkChannel *c = &s->channel[n];
    g_autofree uint8_t *message = NULL;
    uint32_t size;

    if (fifo8_num_free(&c->partial) < len) {
        qemu_log_mask(LOG_GUEST_ERROR, "glink: too long message\n");
        fifo8_reset(&c->partial);
        return;
    }
    fifo8_push_all(&c->partial, data, len);
    if (left) {
        return;
    }
    size = fifo8_num_used(&c->partial);
    message = g_malloc(size);
    fifo8_pop_buf(&c->partial, message, size);
    glink_command(s, CMD_RX_DONE_W_REUSE, FIRST_ID + n, intent, NULL, 0);
    s->services[n].receive(s->opaque, message, size);
}

/* The channel with a number of the other side, or -1 */
static int glink_find_channel(QcomGlink *s, uint32_t id)
{
    for (unsigned n = 0; n < s->num_services; n++) {
        if (s->channel[n].open && s->channel[n].remote_id == id) {
            return n;
        }
    }
    return -1;
}

/* @data has zeros at the end */
static void glink_receive(QcomGlink *s, unsigned cmd, uint32_t param1,
                          uint32_t param2, const uint8_t *data, uint32_t len)
{
    int n = glink_find_channel(s, param1);

    trace_qcom_glink_in(s->smem.host, cmd, param1, param2, len);
    switch (cmd) {
    case CMD_VERSION:
        glink_command(s, CMD_VERSION_ACK, VERSION,
                      param2 & FEATURE_INTENT_REUSE, NULL, 0);
        glink_command(s, CMD_VERSION, VERSION, FEATURE_INTENT_REUSE, NULL, 0);
        return;
    case CMD_VERSION_ACK:
        for (unsigned i = 0; i < s->num_services; i++) {
            const char *name = s->services[i].name;

            glink_command(s, CMD_OPEN, FIRST_ID + i, strlen(name) + 1, name,
                          strlen(name) + 1);
        }
        return;
    case CMD_OPEN:
        glink_open(s, param1, (const char *)data);
        return;
    case CMD_OPEN_ACK:
    case CMD_CLOSE_ACK:
    case CMD_READ_NOTIF:
    case CMD_SIGNALS:
        return;
    }
    if (n < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "glink: command %u for channel %u, "
                      "which isn't open\n", cmd, param1);
        return;
    }
    switch (cmd) {
    case CMD_CLOSE:
        channel_reset(&s->channel[n]);
        glink_command(s, CMD_CLOSE_ACK, param1, 0, NULL, 0);
        break;
    case CMD_INTENT:
        for (uint32_t i = 0; i < param2; i++) {
            glink_add_intent(&s->channel[n], ldl_le_p(data + i * 8),
                             ldl_le_p(data + i * 8 + 4));
        }
        glink_send_queue(s, n);
        break;
    case CMD_RX_DONE:
    case CMD_RX_DONE_W_REUSE:
        glink_rx_done(&s->channel[n], param2, cmd == CMD_RX_DONE_W_REUSE);
        glink_send_queue(s, n);
        break;
    case CMD_RX_INTENT_REQ:
        if (param2 <= MAX_MESSAGE) {
            glink_offer_intent(s, n, param2);
        }
        glink_command(s, CMD_RX_INTENT_REQ_ACK, FIRST_ID + n,
                      param2 <= MAX_MESSAGE, NULL, 0);
        break;
    case CMD_RX_INTENT_REQ_ACK:
        break;
    case CMD_TX_DATA:
    case CMD_TX_DATA_CONT:
        glink_receive_data(s, n, param2, data + 8, ldl_le_p(data),
                           ldl_le_p(data + 4));
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR, "glink: bad command %u\n", cmd);
        break;
    }
}

void qcom_glink_notify(QcomGlink *s)
{
    uint32_t desc_size = DESCRIPTOR_SIZE, size = FIFO_MIN_SIZE;
    uint32_t desc = qcom_smem_get(&s->smem, ITEM_DESCRIPTOR, &desc_size);
    uint32_t fifo = qcom_smem_get(&s->smem, ITEM_RX_FIFO, &size);
    uint32_t head, tail;
    bool notify = false;

    if (!desc || !fifo) {
        return;
    }
    tail = qcom_smem_ldl(desc + RX_TAIL);
    while ((head = qcom_smem_ldl(desc + RX_HEAD)) != tail) {
        uint32_t avail = (head + size - tail) % size, param2, len = 0;
        g_autofree uint8_t *data = NULL;
        uint8_t header[DATA_HEADER_SIZE];
        uint16_t cmd, param1;

        if (head >= size || tail >= size || avail < HEADER_SIZE) {
            break;
        }
        /* Read the position before the data */
        smp_rmb();
        fifo_rw(fifo, size, tail, header, MIN(avail, sizeof(header)), false);
        cmd = lduw_le_p(header);
        param1 = lduw_le_p(header + 2);
        param2 = ldl_le_p(header + 4);
        switch (cmd) {
        case CMD_OPEN:
            len = MIN(param2, size);
            break;
        case CMD_INTENT:
            len = MIN(param2, size / 8) * 8;
            break;
        case CMD_TX_DATA:
        case CMD_TX_DATA_CONT:
            len = 8 + (avail < sizeof(header) ? size :
                       MIN(ldl_le_p(header + 8), size));
            break;
        case CMD_READ_NOTIF:
            notify = true;
            break;
        }
        if (HEADER_SIZE + ROUND_UP(len, 8) > avail) {
            break;
        }
        data = g_malloc0(len + 1);
        fifo_rw(fifo, size, tail + HEADER_SIZE, data, len, false);
        tail = (tail + HEADER_SIZE + ROUND_UP(len, 8)) % size;
        /* From here on, the other side can overwrite the data */
        smp_mb();
        qcom_smem_stl(desc + RX_TAIL, tail);
        glink_receive(s, cmd, param1, param2, data, len);
    }
    if (notify) {
        s->doorbell(s->opaque);
    }
    glink_flush(s);
}

bool qcom_glink_start(QcomGlink *s)
{
    uint32_t desc, desc_size = DESCRIPTOR_SIZE;

    qcom_glink_reset(s);
    if (!qcom_smem_alloc(&s->smem, ITEM_TX_FIFO, FIFO_SIZE)) {
        return false;
    }
    /* The other side creates this. After a restart it exists already. */
    desc = qcom_smem_get(&s->smem, ITEM_DESCRIPTOR, &desc_size);
    if (desc) {
        qcom_smem_stl(desc + RX_TAIL, 0);
        qcom_smem_stl(desc + TX_HEAD, 0);
    }
    return true;
}

void qcom_glink_reset(QcomGlink *s)
{
    timer_del(&s->retry_timer);
    fifo8_reset(&s->out);
    for (unsigned n = 0; n < QCOM_GLINK_CHANNELS; n++) {
        channel_reset(&s->channel[n]);
    }
}

void qcom_glink_init(QcomGlink *s)
{
    timer_init_us(&s->retry_timer, QEMU_CLOCK_VIRTUAL, glink_retry, s);
    fifo8_create(&s->out, OUT_SIZE);
    for (unsigned n = 0; n < QCOM_GLINK_CHANNELS; n++) {
        fifo8_create(&s->channel[n].queue, MAX_MESSAGE);
        fifo8_create(&s->channel[n].partial, MAX_MESSAGE);
    }
}

void qcom_glink_finalize(QcomGlink *s)
{
    timer_deinit(&s->retry_timer);
    fifo8_destroy(&s->out);
    for (unsigned n = 0; n < QCOM_GLINK_CHANNELS; n++) {
        fifo8_destroy(&s->channel[n].queue);
        fifo8_destroy(&s->channel[n].partial);
    }
}

static const VMStateDescription vmstate_intent = {
    .name = "qcom-glink/intent",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(id, QcomGlinkIntent),
        VMSTATE_UINT32(size, QcomGlinkIntent),
        VMSTATE_UINT32(state, QcomGlinkIntent),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_channel = {
    .name = "qcom-glink/channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(open, QcomGlinkChannel),
        VMSTATE_UINT32(remote_id, QcomGlinkChannel),
        VMSTATE_UINT32(next_intent, QcomGlinkChannel),
        VMSTATE_BOOL(intent_requested, QcomGlinkChannel),
        VMSTATE_STRUCT_ARRAY(intent, QcomGlinkChannel, QCOM_GLINK_INTENTS, 1,
                             vmstate_intent, QcomGlinkIntent),
        VMSTATE_FIFO8(queue, QcomGlinkChannel),
        VMSTATE_FIFO8(partial, QcomGlinkChannel),
        VMSTATE_END_OF_LIST()
    },
};

const VMStateDescription vmstate_qcom_glink = {
    .name = "qcom-glink",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER(retry_timer, QcomGlink),
        VMSTATE_FIFO8(out, QcomGlink),
        VMSTATE_STRUCT_ARRAY(channel, QcomGlink, QCOM_GLINK_CHANNELS, 1,
                             vmstate_channel, QcomGlinkChannel),
        VMSTATE_END_OF_LIST()
    },
};
