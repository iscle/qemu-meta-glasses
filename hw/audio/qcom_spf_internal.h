/*
 * Qualcomm signal processing framework (SPF): parts shared by the files of the
 * model
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_AUDIO_QCOM_SPF_INTERNAL_H
#define HW_AUDIO_QCOM_SPF_INTERNAL_H

#include "hw/audio/qcom_spf.h"
#include "qemu/queue.h"

/* Results */
#define SPF_OK                  0
#define SPF_EFAILED             1
#define SPF_EBADPARAM           2
#define SPF_EUNSUPPORTED        3
#define SPF_ENORESOURCE         7
#define SPF_EHANDLE             8
#define SPF_EALREADY            9

/* The graph runs in steps of 2 ms */
#define SPF_TICKS_PER_SECOND    500
#define SPF_MAX_RATE            384000
#define SPF_MAX_CHANNELS        16
#define SPF_MAX_FRAMES          (SPF_MAX_RATE / SPF_TICKS_PER_SECOND)

/* Samples before a block which the filter for other rates needs */
#define SPF_FILTER_LOBES        8
#define SPF_FILTER_HALF         (SPF_FILTER_LOBES * SPF_MAX_RATE / 8000)
#define SPF_HISTORY             (2 * SPF_FILTER_HALF + 2)

typedef struct SpfFormat {
    bool pcm;
    uint32_t rate;              /* 0: like the input */
    uint16_t channels;          /* 0: like the input */
    uint16_t bits;              /* in memory; 0: like the input */
    uint16_t q;                 /* number of fractional bits */
    bool planar;
    uint8_t map[SPF_MAX_CHANNELS];
} SpfFormat;

/* Sound of one tick */
typedef struct SpfBlock {
    SpfFormat format;
    unsigned frames;            /* 0: there is nothing to play */
    float data[SPF_MAX_CHANNELS][SPF_MAX_FRAMES];
} SpfBlock;

/* Shared memory */
typedef struct SpfRegion {
    uint32_t handle;
    uint32_t base, size;
    bool offset_mode;           /* addresses are relative to base */
    QTAILQ_ENTRY(SpfRegion) next;
} SpfRegion;

/* Graphs consist of subgraphs, which the client starts and stops */
typedef struct SpfSubgraph {
    uint32_t id;
    bool started;
    QTAILQ_ENTRY(SpfSubgraph) next;
} SpfSubgraph;

#define SPF_CONFIG_WORDS        256
#define SPF_NUM_WATERMARKS      8

typedef struct SpfModule {
    uint32_t instance;
    uint32_t id;
    uint32_t subgraph;

    SpfFormat format;
    uint32_t interface[2];      /* sound interface: type and number */
    /* Parameters which describe the mixing or routing of channels, raw */
    uint32_t config_len[2];
    uint32_t config[2][SPF_CONFIG_WORDS];
    /* Volume */
    uint32_t gain;              /* Q13 */
    uint32_t channel_gain[SPF_MAX_CHANNELS * 2]; /* by channel type, Q28 */
    bool mute;
    uint32_t channel_mute;      /* mask of channel types */
    bool paused;
    /* Ring buffer, and where to write the position in it */
    uint64_t ring, position;
    uint32_t ring_handle, position_handle;
    uint32_t ring_size, ring_index;
    uint32_t num_watermarks;
    uint32_t watermark[SPF_NUM_WATERMARKS];
    /* Progress of a stream */
    uint64_t session_us;
    uint64_t session_end_us;

    /* The last samples, for filters. This isn't migrated. */
    float (*history)[SPF_HISTORY];
    SpfFormat history_format;

    QTAILQ_ENTRY(SpfModule) next;
} SpfModule;

/* A connection from an output of a module to an input of another one */
typedef struct SpfLink {
    uint32_t src, src_port;
    uint32_t dst, dst_port;

    uint64_t tick;              /* when the block was made */
    SpfBlock *block;
    QTAILQ_ENTRY(SpfLink) next;
} SpfLink;

/* Where to send a message */
typedef struct SpfClient {
    uint32_t port;
    uint32_t token;
    uint8_t domain;
} SpfClient;

/* A client wants to know about something */
typedef struct SpfEvent {
    uint32_t instance;
    uint32_t id;
    SpfClient client;
    QTAILQ_ENTRY(SpfEvent) next;
} SpfEvent;

enum {
    SPF_BUFFER_WRITE,           /* sound to play */
    SPF_BUFFER_FORMAT,
    SPF_BUFFER_EOS,
    SPF_BUFFER_READ,            /* memory for recorded sound */
};

/* Something in the queue of a module at the end of a graph */
typedef struct SpfBuffer {
    uint32_t instance;
    uint32_t type;
    SpfClient client;
    uint64_t addr, metadata;
    uint32_t handle, metadata_handle;
    uint32_t size, done;
    uint64_t timestamp;
    bool timestamp_valid;
    SpfFormat format;
    QTAILQ_ENTRY(SpfBuffer) next;
} SpfBuffer;

/* qcom_spf.c */
SpfModule *spf_find_module(QcomSpfState *s, uint32_t instance);
bool spf_is_started(QcomSpfState *s, const SpfModule *m);
bool spf_read(QcomSpfState *s, uint32_t handle, uint64_t addr, void *data,
              uint32_t len);
bool spf_write(QcomSpfState *s, uint32_t handle, uint64_t addr,
               const void *data, uint32_t len);
void spf_raise_event(QcomSpfState *s, SpfModule *m, uint32_t id,
                     const void *data, uint32_t len);
void spf_complete_buffer(QcomSpfState *s, SpfBuffer *b, uint32_t status);

/* qcom_spf_graph.c */
void spf_graph_init(QcomSpfState *s);
void spf_graph_finalize(QcomSpfState *s);
void spf_graph_update(QcomSpfState *s);
void spf_init_module(SpfModule *m);
uint32_t spf_set_param(QcomSpfState *s, SpfModule *m, uint32_t id,
                       const uint8_t *data, uint32_t len);
/* The result has at most @size bytes; returns the number, or 0 if unknown */
uint32_t spf_get_param(QcomSpfState *s, SpfModule *m, uint32_t id,
                       uint8_t *data, uint32_t size);
uint32_t spf_event_config(SpfModule *m, uint32_t id, const uint8_t *data,
                          uint32_t len);
bool spf_parse_media_format(SpfFormat *f, const uint8_t *data, uint32_t len);

#endif
