/*
 * Qualcomm G-Link: channels between processors through shared memory, for
 * models of the remote processors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_GLINK_H
#define HW_MISC_QCOM_GLINK_H

#include "hw/misc/qcom_smem.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"

#define QCOM_GLINK_CHANNELS     4
#define QCOM_GLINK_INTENTS      128

typedef struct QcomGlinkService {
    const char *name;
    /* Buffers to offer to the other side */
    uint32_t intent_size;
    uint32_t num_intents;
    void (*receive)(void *opaque, const uint8_t *data, size_t len);
} QcomGlinkService;

/* A buffer which the other side offers */
typedef struct QcomGlinkIntent {
    uint32_t id;
    uint32_t size;
    uint32_t state;
} QcomGlinkIntent;

typedef struct QcomGlinkChannel {
    bool open;                  /* by the other side */
    uint32_t remote_id;
    uint32_t next_intent;
    bool intent_requested;
    QcomGlinkIntent intent[QCOM_GLINK_INTENTS];
    Fifo8 queue;                /* messages which wait for a buffer */
    Fifo8 partial;              /* received part of a message */
} QcomGlinkChannel;

typedef struct QcomGlink {
    /* Set by the user */
    QcomSmem smem;
    const QcomGlinkService *services;
    unsigned num_services;
    void (*doorbell)(void *opaque);
    void *opaque;

    QEMUTimer retry_timer;
    Fifo8 out;                  /* what doesn't fit into the shared memory */
    QcomGlinkChannel channel[QCOM_GLINK_CHANNELS];
} QcomGlink;

extern const VMStateDescription vmstate_qcom_glink;

void qcom_glink_init(QcomGlink *s);
void qcom_glink_finalize(QcomGlink *s);
void qcom_glink_reset(QcomGlink *s);
/* Create the shared memory of this side. The mutex of it must be held. */
bool qcom_glink_start(QcomGlink *s);
/* The other side rang */
void qcom_glink_notify(QcomGlink *s);
/* @service is an index into the list of services */
void qcom_glink_send(QcomGlink *s, unsigned service, const void *data,
                     size_t len);

#endif
