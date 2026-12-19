/*
 * The microcontroller's side of Meta's "STP" link over SPI
 *
 * QEMU interface:
 *  + unnamed GPIO input: the SoC has data, active low. Each falling edge asks
 *    for a transaction.
 *  + unnamed GPIO output: request for a transaction, active low.
 *  + named GPIO input "reset": holds the microcontroller in reset
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_MISC_META_STP_H
#define HW_MISC_META_STP_H

#include "hw/core/resettable.h"
#include "hw/ssi/ssi.h"
#include "qemu/fifo8.h"
#include "qom/object.h"

#define TYPE_META_STP "meta-stp"
OBJECT_DECLARE_TYPE(MetaStpState, MetaStpClass, META_STP)

#define META_STP_CHANNELS   32
#define META_STP_PACKET     256

struct MetaStpState {
    SSIPeripheral parent_obj;

    qemu_irq request;
    QEMUTimer *timer;

    uint8_t tx[META_STP_PACKET];
    uint8_t rx[META_STP_PACKET];
    uint32_t pos;
    /* The line which holds the microcontroller in reset */
    bool in_reset;
    /* Whether the firmware of the microcontroller is up */
    bool running;
    /* Whether both sides agreed to exchange data */
    bool online;
    bool requesting;
    bool soc_has_data;
    /* One bit per channel */
    uint32_t announce;      /* channels to tell the SoC about */
    uint32_t connected;     /* opened by the SoC */
    uint32_t soc_ready;     /* with room for data in the SoC */
    uint32_t sent_ready;    /* what the SoC knows of our own room */
    uint8_t last_channel;
    /* When to send what can wait */
    int64_t flush_at;
    Fifo8 out[META_STP_CHANNELS];
};

struct MetaStpClass {
    SSIPeripheralClass parent_class;

    ResettablePhases parent_phases;
    /* Channels which the microcontroller has open, one bit each */
    uint32_t channels;
    /* The microcontroller is reset, after its connections are gone */
    void (*reset)(MetaStpState *s);
    /*
     * The microcontroller leaves the reset. Returns whether its firmware is up
     * already; meta_stp_start() starts it otherwise.
     */
    bool (*boot)(MetaStpState *s);
    /* The SoC opened or closed a channel */
    void (*connect)(MetaStpState *s, unsigned channel, bool connected);
    void (*receive)(MetaStpState *s, unsigned channel,
                    const uint8_t *data, size_t len);
};

/* The firmware of the microcontroller is up */
void meta_stp_start(MetaStpState *s);

/*
 * Queue data for the SoC, all or nothing. Returns false if the channel is not
 * connected or there is no room. The data may wait for up to @delay_ns.
 */
bool meta_stp_send(MetaStpState *s, unsigned channel,
                   const void *data, size_t len, int64_t delay_ns);

/* Whether @channel has a connection */
static inline bool meta_stp_connected(MetaStpState *s, unsigned channel)
{
    return s->connected & (1u << channel);
}

extern const VMStateDescription vmstate_meta_stp;

#define VMSTATE_META_STP(_field, _state) \
    VMSTATE_STRUCT(_field, _state, 1, vmstate_meta_stp, MetaStpState)

#endif
