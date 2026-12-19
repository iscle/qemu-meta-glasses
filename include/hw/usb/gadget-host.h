/*
 * A USB host for an emulated device controller
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_USB_GADGET_HOST_H
#define HW_USB_GADGET_HOST_H

#include "chardev/char-fe.h"
#include "hw/core/qdev.h"
#include "qemu/timer.h"
#include "qom/object.h"

#define TYPE_GADGET_HOST "usb-gadget-host"
OBJECT_DECLARE_SIMPLE_TYPE(GadgetHost, GADGET_HOST)

typedef enum GadgetStatus {
    GADGET_OK,
    GADGET_STALL,
} GadgetStatus;

/* Completion of a transfer. Data is that received from the device. */
typedef void GadgetDone(GadgetHost *h, GadgetStatus status,
                        const uint8_t *data, size_t len);

/*
 * What the device controller does for the host. Each starts a transfer, which
 * the controller finishes later with done. There is at most one transfer on
 * endpoint 0, and one per direction on the others.
 */
typedef struct GadgetPortOps {
    /* The bus resets: the device is at address 0, in high speed */
    void (*reset)(void *udc);
    /*
     * The cable is unplugged: drop all transfers, without calling their
     * completions. The bus reset drops them as well.
     */
    void (*disconnect)(void *udc);
    /* A control transfer; data is what the host sends if it sends */
    void (*control)(void *udc, const uint8_t *setup, const uint8_t *data,
                    GadgetDone *done);
    /*
     * Send len bytes to endpoint ep. The last packet is short, or with zlp
     * followed by one of no bytes, so that the transfer ends there.
     */
    void (*out)(void *udc, unsigned ep, const uint8_t *data, size_t len,
                bool zlp, GadgetDone *done);
    /* Receive at most max bytes from endpoint ep, until a short packet */
    void (*in)(void *udc, unsigned ep, size_t max, GadgetDone *done);
} GadgetPortOps;

/* An interface of the device, and the character device it is bridged to */
typedef struct GadgetFunction {
    CharFrontend chr;
    bool found;
    uint8_t ep_in;
    uint8_t ep_out;
    uint16_t out_packet;
    bool in_busy;
    bool out_busy;
    /* Drop what is buffered once the transfer out ends */
    bool drop;
    /* Bytes from the character device, and the next ones to send */
    uint8_t *buf;
    size_t len;
    size_t sending;
    /* adb: the header went out; fastboot: bytes left of the message */
    uint32_t stage;
    bool handshake;
} GadgetFunction;

/*
 * QEMU interface:
 *  + QOM properties "adb", "fastboot": character devices for these interfaces
 *    of the device, which speak the protocols over TCP of Android's adb and
 *    fastboot. The host tools connect with "adb connect" and "fastboot -s tcp:".
 *  + QOM property "connected": whether the cable is plugged in
 *  + unnamed GPIO output 0: high while the cable is plugged in
 */
struct GadgetHost {
    DeviceState parent_obj;

    const GadgetPortOps *ops;
    void *udc;
    qemu_irq vbus;
    QEMUTimer *timer;

    bool connected;
    bool pullup;
    /* The step of the enumeration, and what it has found */
    int state;
    uint8_t descriptor[4096];
    size_t descriptor_len;
    uint8_t configuration;

    GadgetFunction adb;
    GadgetFunction fastboot;
};

/* Connect a device controller */
void gadget_host_attach(GadgetHost *h, const GadgetPortOps *ops, void *udc);

/* The device switches its pull-up resistor; on asks the host to enumerate */
void gadget_host_pullup(GadgetHost *h, bool on);

#endif
