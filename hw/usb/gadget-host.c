/*
 * A USB host for an emulated device controller
 *
 * This is the other end of the cable of a device that QEMU emulates: a host
 * computer with Android's tools. It enumerates the device as a host does,
 * selects its first configuration, and passes the data of two interfaces to
 * character devices:
 *
 *  - adb (class 0xff, subclass 0x42, protocol 1). The protocol over TCP is the
 *    same as over USB. Over USB each message is two transfers, the header and
 *    then the payload, and adbd checks that. The host ends transfers which are
 *    multiples of the packet size with a packet of no bytes.
 *  - fastboot (class 0xff, subclass 0x42, protocol 3). Over TCP, both sides
 *    send "FB01" first, and each message has its size as 8 bytes, big endian,
 *    in front. Over USB a message is a transfer; the data of a download
 *    ends where its size says.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "chardev/char-fe.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "hw/usb/gadget-host.h"
#include "migration/vmstate.h"
#include "system/reset.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "trace.h"

/* The enumeration */
enum {
    ENUM_IDLE,
    ENUM_RESET,             /* waits for the end of the bus reset */
    ENUM_DEVICE_SHORT,      /* the first bytes of the device descriptor */
    ENUM_ADDRESS,
    ENUM_DEVICE,
    ENUM_CONFIG_SHORT,      /* the configuration's descriptor alone */
    ENUM_CONFIG,            /* with those of its interfaces and endpoints */
    ENUM_SET_CONFIG,
    ENUM_CONFIGURED,
    ENUM_FAILED,
    ENUM_REPLUG,            /* after loading a snapshot */
};

#define ADDRESS                 1

/* Times in virtual time */
#define RESET_START_NS          (100 * SCALE_MS)        /* after the pull-up */
#define RESET_NS                (20 * SCALE_MS)

/* Requests and descriptors of chapter 9 of the USB specification */
#define REQ_GET_DESCRIPTOR      6
#define REQ_SET_ADDRESS         5
#define REQ_SET_CONFIGURATION   9
#define DT_DEVICE               1
#define DT_CONFIG               2
#define DT_INTERFACE            4
#define DT_ENDPOINT             5

/* The largest message of adb: header and payload */
#define ADB_HEADER              24
#define ADB_MAX                 (ADB_HEADER + 1 * MiB)
#define FASTBOOT_BUF            (64 * KiB)
#define FASTBOOT_HEADER         8
#define IN_MAX                  (64 * KiB)

static void gadget_host_enumerate(GadgetHost *h);
static void function_out(GadgetHost *h, GadgetFunction *f);

static bool is_adb(GadgetHost *h, GadgetFunction *f)
{
    return f == &h->adb;
}

static const char *function_name(GadgetHost *h, GadgetFunction *f)
{
    return is_adb(h, f) ? "adb" : "fastboot";
}

/* Forget what the device was, and its transfers */
static void gadget_host_forget(GadgetHost *h)
{
    GadgetFunction *fns[] = { &h->adb, &h->fastboot };

    for (int i = 0; i < ARRAY_SIZE(fns); i++) {
        GadgetFunction *f = fns[i];

        /*
         * The device has gone from the bus, so its session is over: the
         * client sees that, as it would over USB, and connects anew.
         */
        if (f->found) {
            qemu_chr_fe_disconnect(&f->chr);
        }
        f->found = false;
        f->in_busy = f->out_busy = false;
        f->sending = 0;
        if (f->drop) {
            f->len = 0;
            f->drop = false;
        }
        /* A message which was on its way is lost: start the next one anew */
        if (is_adb(h, f)) {
            f->len = 0;
            f->stage = 0;
        }
    }
    h->configuration = 0;
    h->descriptor_len = 0;
}

static void gadget_host_set_state(GadgetHost *h, int state)
{
    trace_gadget_host_state(state);
    h->state = state;
}

/* Plug the cable in or out, or a pull-up changes: what is on the bus now */
static void gadget_host_update(GadgetHost *h)
{
    bool attached = h->connected && h->pullup && h->ops;

    if (attached && h->state == ENUM_IDLE) {
        gadget_host_set_state(h, ENUM_RESET);
        timer_mod(h->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RESET_START_NS);
    } else if (!attached && h->state != ENUM_IDLE) {
        timer_del(h->timer);
        gadget_host_set_state(h, ENUM_IDLE);
        if (h->ops) {
            h->ops->disconnect(h->udc);
        }
        gadget_host_forget(h);
    }
}

/* Character devices */

static int function_can_read(GadgetHost *h, GadgetFunction *f)
{
    size_t size = is_adb(h, f) ? ADB_MAX : FASTBOOT_BUF;

    if (h->state != ENUM_CONFIGURED || !f->found || f->drop) {
        return 0;
    }
    return size - f->len;
}

static void function_read(GadgetHost *h, GadgetFunction *f, const uint8_t *buf,
                          int size)
{
    size_t room = function_can_read(h, f);

    size = MIN(size, room);
    memcpy(f->buf + f->len, buf, size);
    f->len += size;
    function_out(h, f);
}

static void function_event(GadgetHost *h, GadgetFunction *f,
                           QEMUChrEvent event)
{
    if (event != CHR_EVENT_CLOSED && event != CHR_EVENT_OPENED) {
        return;
    }
    trace_gadget_host_chr(function_name(h, f), event == CHR_EVENT_OPENED);
    /* A new client starts with a new stream */
    if (f->out_busy) {
        f->drop = true;
    } else {
        f->len = 0;
    }
    f->stage = 0;
    f->handshake = false;
}

static int adb_can_read(void *opaque)
{
    GadgetHost *h = opaque;

    return function_can_read(h, &h->adb);
}

static void adb_read(void *opaque, const uint8_t *buf, int size)
{
    GadgetHost *h = opaque;

    function_read(h, &h->adb, buf, size);
}

static void adb_event(void *opaque, QEMUChrEvent event)
{
    GadgetHost *h = opaque;

    function_event(h, &h->adb, event);
}

static int fastboot_can_read(void *opaque)
{
    GadgetHost *h = opaque;

    return function_can_read(h, &h->fastboot);
}

static void fastboot_read(void *opaque, const uint8_t *buf, int size)
{
    GadgetHost *h = opaque;

    function_read(h, &h->fastboot, buf, size);
}

static void fastboot_event(void *opaque, QEMUChrEvent event)
{
    GadgetHost *h = opaque;

    function_event(h, &h->fastboot, event);
}

/* Transfers of the interfaces */

static void function_in(GadgetHost *h, GadgetFunction *f);

static void function_in_done(GadgetHost *h, GadgetFunction *f,
                             GadgetStatus status, const uint8_t *data,
                             size_t len)
{
    f->in_busy = false;
    if (status != GADGET_OK) {
        return;
    }
    trace_gadget_host_in(function_name(h, f), len);
    if (!is_adb(h, f)) {
        uint8_t header[FASTBOOT_HEADER];

        stq_be_p(header, len);
        qemu_chr_fe_write_all(&f->chr, header, sizeof(header));
    }
    qemu_chr_fe_write_all(&f->chr, data, len);
    function_in(h, f);
}

static void adb_in_done(GadgetHost *h, GadgetStatus status,
                        const uint8_t *data, size_t len)
{
    function_in_done(h, &h->adb, status, data, len);
}

static void fastboot_in_done(GadgetHost *h, GadgetStatus status,
                             const uint8_t *data, size_t len)
{
    function_in_done(h, &h->fastboot, status, data, len);
}

/* As a host does, ask for data from the device all the time */
static void function_in(GadgetHost *h, GadgetFunction *f)
{
    if (h->state != ENUM_CONFIGURED || !f->found || f->in_busy ||
        !qemu_chr_fe_backend_connected(&f->chr)) {
        return;
    }
    f->in_busy = true;
    h->ops->in(h->udc, f->ep_in, IN_MAX,
               is_adb(h, f) ? adb_in_done : fastboot_in_done);
}

static void function_out_done(GadgetHost *h, GadgetFunction *f,
                              GadgetStatus status)
{
    f->out_busy = false;
    if (status != GADGET_OK) {
        return;
    }
    if (f->drop) {
        f->len = 0;
        f->drop = false;
        f->stage = 0;
    } else {
        /* sending: how many bytes of the buffer the transfer used up */
        f->len -= f->sending;
        memmove(f->buf, f->buf + f->sending, f->len);
        if (is_adb(h, f)) {
            f->stage = !f->sending;
        }
    }
    f->sending = 0;
    function_out(h, f);
    qemu_chr_fe_accept_input(&f->chr);
}

static void adb_out_done(GadgetHost *h, GadgetStatus status,
                         const uint8_t *data, size_t len)
{
    function_out_done(h, &h->adb, status);
}

static void fastboot_out_done(GadgetHost *h, GadgetStatus status,
                              const uint8_t *data, size_t len)
{
    function_out_done(h, &h->fastboot, status);
}

/*
 * The next transfer of adb: once a message is here, its header, then its
 * payload. The header stays in the buffer until the payload went out.
 */
static bool adb_next(GadgetFunction *f, size_t *offset, size_t *n, bool *zlp)
{
    uint32_t payload;

    if (f->len < ADB_HEADER) {
        return false;
    }
    payload = ldl_le_p(f->buf + 12);
    if (ADB_HEADER + (size_t)payload > ADB_MAX) {
        /* No adb sends this. Give up on the stream. */
        qemu_log_mask(LOG_GUEST_ERROR, "gadget-host: adb message too big\n");
        f->len = 0;
        return false;
    }
    if (f->len < ADB_HEADER + payload) {
        return false;
    }
    if (f->stage == 0) {
        *offset = 0;
        *n = ADB_HEADER;
        f->sending = payload ? 0 : ADB_HEADER;
    } else {
        *offset = ADB_HEADER;
        *n = payload;
        *zlp = true;
        f->sending = ADB_HEADER + payload;
    }
    return true;
}

/* The next part of a fastboot message, which may be long: a download */
static bool fastboot_next(GadgetHost *h, GadgetFunction *f, size_t *n)
{
    static const uint8_t version[4] = "FB01";

    if (!f->handshake) {
        if (f->len < sizeof(version)) {
            return false;
        }
        qemu_chr_fe_write_all(&f->chr, version, sizeof(version));
        f->handshake = true;
        f->len -= sizeof(version);
        memmove(f->buf, f->buf + sizeof(version), f->len);
    }
    while (!f->stage) {
        if (f->len < FASTBOOT_HEADER) {
            return false;
        }
        f->stage = MIN(ldq_be_p(f->buf), UINT32_MAX);
        f->len -= FASTBOOT_HEADER;
        memmove(f->buf, f->buf + FASTBOOT_HEADER, f->len);
    }
    *n = MIN(f->len, f->stage);
    /* Only the end of the message may be a short packet */
    if (*n < f->stage) {
        *n -= *n % f->out_packet;
    }
    f->sending = *n;
    return *n;
}

static void function_out(GadgetHost *h, GadgetFunction *f)
{
    size_t offset = 0, n = 0;
    bool zlp = false;

    if (h->state != ENUM_CONFIGURED || !f->found || f->out_busy || f->drop) {
        return;
    }
    if (is_adb(h, f) ? !adb_next(f, &offset, &n, &zlp)
                     : !fastboot_next(h, f, &n)) {
        return;
    }
    if (!is_adb(h, f)) {
        f->stage -= n;
    }
    f->out_busy = true;
    trace_gadget_host_out(function_name(h, f), n);
    h->ops->out(h->udc, f->ep_out, f->buf + offset, n, zlp,
                is_adb(h, f) ? adb_out_done : fastboot_out_done);
}

/* Enumeration */

static void enum_control(GadgetHost *h, uint8_t type, uint8_t request,
                         uint16_t value, uint16_t length);

/* Find the interfaces in the configuration descriptor */
static void gadget_host_parse(GadgetHost *h)
{
    const uint8_t *d = h->descriptor;
    size_t len = h->descriptor_len;
    GadgetFunction *f = NULL;

    for (size_t i = 0; i + 2 <= len && d[i] >= 2; i += d[i]) {
        const uint8_t *desc = d + i;

        if (i + desc[0] > len) {
            break;
        }
        if (desc[1] == DT_INTERFACE && desc[0] >= 9) {
            f = NULL;
            /* Alternate settings other than the first are not used */
            if (desc[3] == 0 && desc[5] == 0xff && desc[6] == 0x42) {
                if (desc[7] == 1) {
                    f = &h->adb;
                } else if (desc[7] == 3) {
                    f = &h->fastboot;
                }
            }
            if (f) {
                f->found = desc[4] == 2;
                f->ep_in = f->ep_out = 0;
            }
        } else if (desc[1] == DT_ENDPOINT && desc[0] >= 7 && f &&
                   (desc[3] & 3) == 2) {
            if (desc[2] & 0x80) {
                f->ep_in = desc[2] & 0xf;
            } else {
                f->ep_out = desc[2] & 0xf;
                f->out_packet = lduw_le_p(desc + 4) ?: 512;
            }
        }
    }
    if (h->adb.found && (!h->adb.ep_in || !h->adb.ep_out)) {
        h->adb.found = false;
    }
    if (h->fastboot.found && (!h->fastboot.ep_in || !h->fastboot.ep_out)) {
        h->fastboot.found = false;
    }
    trace_gadget_host_found(h->adb.found, h->fastboot.found);
}

static void enum_done(GadgetHost *h, GadgetStatus status, const uint8_t *data,
                      size_t len)
{
    if (status != GADGET_OK) {
        qemu_log_mask(LOG_GUEST_ERROR, "gadget-host: enumeration step %d "
                      "stalled\n", h->state);
        gadget_host_set_state(h, ENUM_FAILED);
        return;
    }
    switch (h->state) {
    case ENUM_DEVICE_SHORT:
        gadget_host_set_state(h, ENUM_ADDRESS);
        enum_control(h, 0x00, REQ_SET_ADDRESS, ADDRESS, 0);
        break;
    case ENUM_ADDRESS:
        gadget_host_set_state(h, ENUM_DEVICE);
        enum_control(h, 0x80, REQ_GET_DESCRIPTOR, DT_DEVICE << 8, 18);
        break;
    case ENUM_DEVICE:
        gadget_host_set_state(h, ENUM_CONFIG_SHORT);
        enum_control(h, 0x80, REQ_GET_DESCRIPTOR, DT_CONFIG << 8, 9);
        break;
    case ENUM_CONFIG_SHORT:
        if (len < 9) {
            gadget_host_set_state(h, ENUM_FAILED);
            break;
        }
        h->configuration = data[5];
        gadget_host_set_state(h, ENUM_CONFIG);
        enum_control(h, 0x80, REQ_GET_DESCRIPTOR, DT_CONFIG << 8,
                     MIN(lduw_le_p(data + 2), sizeof(h->descriptor)));
        break;
    case ENUM_CONFIG:
        memcpy(h->descriptor, data, MIN(len, sizeof(h->descriptor)));
        h->descriptor_len = MIN(len, sizeof(h->descriptor));
        gadget_host_parse(h);
        gadget_host_set_state(h, ENUM_SET_CONFIG);
        enum_control(h, 0x00, REQ_SET_CONFIGURATION, h->configuration, 0);
        break;
    case ENUM_SET_CONFIG:
        gadget_host_set_state(h, ENUM_CONFIGURED);
        function_in(h, &h->adb);
        function_in(h, &h->fastboot);
        function_out(h, &h->adb);
        function_out(h, &h->fastboot);
        qemu_chr_fe_accept_input(&h->adb.chr);
        qemu_chr_fe_accept_input(&h->fastboot.chr);
        break;
    }
}

static void enum_control(GadgetHost *h, uint8_t type, uint8_t request,
                         uint16_t value, uint16_t length)
{
    uint8_t setup[8] = { type, request };

    stw_le_p(setup + 2, value);
    stw_le_p(setup + 4, 0);
    stw_le_p(setup + 6, length);
    h->ops->control(h->udc, setup, NULL, enum_done);
}

static void gadget_host_enumerate(GadgetHost *h)
{
    gadget_host_forget(h);
    gadget_host_set_state(h, ENUM_DEVICE_SHORT);
    enum_control(h, 0x80, REQ_GET_DESCRIPTOR, DT_DEVICE << 8, 64);
}

static void gadget_host_timer(void *opaque)
{
    GadgetHost *h = opaque;

    switch (h->state) {
    case ENUM_REPLUG:
        /* Transfers in flight are not in snapshots: plug the cable again */
        gadget_host_set_state(h, ENUM_FAILED);
        h->pullup = false;
        gadget_host_update(h);
        h->pullup = true;
        gadget_host_update(h);
        break;
    case ENUM_RESET:
        h->ops->reset(h->udc);
        gadget_host_set_state(h, ENUM_DEVICE_SHORT);
        timer_mod(h->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RESET_NS);
        break;
    case ENUM_DEVICE_SHORT:
        gadget_host_enumerate(h);
        break;
    }
}

void gadget_host_attach(GadgetHost *h, const GadgetPortOps *ops, void *udc)
{
    h->ops = ops;
    h->udc = udc;
}

void gadget_host_pullup(GadgetHost *h, bool on)
{
    if (h->pullup != on) {
        trace_gadget_host_pullup(on);
        h->pullup = on;
        gadget_host_update(h);
    }
}

static bool gadget_host_get_connected(Object *obj, Error **errp)
{
    return GADGET_HOST(obj)->connected;
}

static void gadget_host_set_connected(Object *obj, bool value, Error **errp)
{
    GadgetHost *h = GADGET_HOST(obj);

    h->connected = value;
    if (DEVICE(obj)->realized) {
        qemu_set_irq(h->vbus, value);
        gadget_host_update(h);
    }
}

static void gadget_host_realize(DeviceState *dev, Error **errp)
{
    GadgetHost *h = GADGET_HOST(dev);

    h->adb.buf = g_malloc(ADB_MAX);
    h->fastboot.buf = g_malloc(FASTBOOT_BUF);
    h->adb.out_packet = h->fastboot.out_packet = 512;
    qemu_chr_fe_set_handlers(&h->adb.chr, adb_can_read, adb_read, adb_event,
                             NULL, h, NULL, true);
    qemu_chr_fe_set_handlers(&h->fastboot.chr, fastboot_can_read,
                             fastboot_read, fastboot_event, NULL, h, NULL,
                             true);
    /* A cable for the tools is plugged in from the start */
    if (qemu_chr_fe_backend_connected(&h->adb.chr) ||
        qemu_chr_fe_backend_connected(&h->fastboot.chr)) {
        h->connected = true;
    }
    h->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gadget_host_timer, h);
    /* Not on a bus */
    qemu_register_resettable(OBJECT(dev));
}

static void gadget_host_unrealize(DeviceState *dev)
{
    GadgetHost *h = GADGET_HOST(dev);

    qemu_unregister_resettable(OBJECT(dev));
    timer_free(h->timer);
    g_free(h->adb.buf);
    g_free(h->fastboot.buf);
}

static void gadget_host_reset_hold(Object *obj, ResetType type)
{
    GadgetHost *h = GADGET_HOST(obj);

    timer_del(h->timer);
    h->pullup = false;
    gadget_host_set_state(h, ENUM_IDLE);
    gadget_host_forget(h);
}

static void gadget_host_reset_exit(Object *obj, ResetType type)
{
    GadgetHost *h = GADGET_HOST(obj);

    qemu_set_irq(h->vbus, h->connected);
}

static int gadget_host_post_load(void *opaque, int version_id)
{
    GadgetHost *h = opaque;

    gadget_host_forget(h);
    if (h->state != ENUM_IDLE) {
        gadget_host_set_state(h, ENUM_REPLUG);
        timer_mod(h->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL));
    }
    return 0;
}

static const VMStateDescription vmstate_gadget_host = {
    .name = TYPE_GADGET_HOST,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = gadget_host_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(connected, GadgetHost),
        VMSTATE_BOOL(pullup, GadgetHost),
        VMSTATE_INT32(state, GadgetHost),
        VMSTATE_END_OF_LIST()
    },
};

static const Property gadget_host_properties[] = {
    DEFINE_PROP_CHR("adb", GadgetHost, adb.chr),
    DEFINE_PROP_CHR("fastboot", GadgetHost, fastboot.chr),
};

static void gadget_host_init(Object *obj)
{
    GadgetHost *h = GADGET_HOST(obj);

    qdev_init_gpio_out(DEVICE(obj), &h->vbus, 1);
    object_property_add_bool(obj, "connected", gadget_host_get_connected,
                             gadget_host_set_connected);
}

static void gadget_host_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "USB host with adb and fastboot";
    dc->realize = gadget_host_realize;
    dc->unrealize = gadget_host_unrealize;
    dc->vmsd = &vmstate_gadget_host;
    rc->phases.hold = gadget_host_reset_hold;
    rc->phases.exit = gadget_host_reset_exit;
    device_class_set_props(dc, gadget_host_properties);
}

static const TypeInfo gadget_host_types[] = {
    {
        .name = TYPE_GADGET_HOST,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(GadgetHost),
        .instance_init = gadget_host_init,
        .class_init = gadget_host_class_init,
    },
};
DEFINE_TYPES(gadget_host_types)
