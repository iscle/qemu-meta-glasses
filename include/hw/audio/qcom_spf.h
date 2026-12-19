/*
 * Qualcomm signal processing framework (SPF): the audio firmware of a DSP
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_AUDIO_QCOM_SPF_H
#define HW_AUDIO_QCOM_SPF_H

#include "hw/core/qdev.h"
#include "qemu/audio.h"
#include "qemu/fifo8.h"
#include "qemu/timer.h"
#include "qom/object.h"
#include "system/memory.h"

/*
 * QEMU interface:
 *  + QOM property "dma": the memory region through which the DSP reads and
 *    writes the buffers of its clients
 *  + QOM property "audiodev": the host's loudspeakers and microphone
 *  + "send" and "send_opaque", set by the model of the DSP: send a packet to
 *    the application processors
 *  + qcom_spf_receive(): a packet from the application processors
 *  + qcom_spf_stop(): the DSP stops, or starts anew
 */
#define TYPE_QCOM_SPF "qcom-spf"
OBJECT_DECLARE_SIMPLE_TYPE(QcomSpfState, QCOM_SPF)

struct QcomSpfState {
    DeviceState parent_obj;

    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    void (*send)(void *opaque, const void *packet, size_t len);
    void *send_opaque;

    /* Shared memory, and graphs of modules */
    uint32_t next_handle;
    QTAILQ_HEAD(, SpfRegion) regions;
    QTAILQ_HEAD(, SpfSubgraph) subgraphs;
    QTAILQ_HEAD(, SpfModule) modules;
    QTAILQ_HEAD(, SpfLink) links;
    QTAILQ_HEAD(, SpfEvent) events;
    QTAILQ_HEAD(, SpfBuffer) buffers;

    /* The clock of the sound interfaces */
    QEMUTimer timer;
    uint64_t tick;
    uint8_t *scratch;           /* for samples; not on the stack of a thread */

    /* Host */
    AudioBackend *audio_be;
    SWVoiceOut *voice_out;
    SWVoiceIn *voice_in;
    Fifo8 speaker;
    Fifo8 microphone;
    uint32_t silence;           /* frames not yet added to the sound */
    bool playing;
    bool recording;
    uint64_t last_recording;    /* tick */
};

void qcom_spf_receive(QcomSpfState *s, const uint8_t *packet, size_t len);
void qcom_spf_stop(QcomSpfState *s);

#endif
