/*
 * Qualcomm signal processing framework (SPF): the audio firmware of a DSP
 *
 * The firmware for the Hexagon processor doesn't run in this model. Instead it
 * models what the firmware does for its clients, with the interface of
 * AudioReach (https://github.com/Audioreach). Packets of the generic packet
 * router (GPR) go to these services:
 *  - the audio processing manager (APM): shared memory, and graphs of
 *    modules for sound. See qcom_spf_graph.c for the modules.
 *  - the proxy resource manager (PRM): clocks and power
 *  - the module database (AMDB): loading of modules
 *  - the modules themselves: buffers with sound
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "qcom_spf_internal.h"
#include "trace.h"

/* All fields are little-endian */
typedef struct QEMU_PACKED GprHeader {
    uint32_t size;              /* 0: version, 4: header words, 8: bytes */
    uint8_t dst_domain;
    uint8_t src_domain;
    uint8_t client_data;
    uint8_t reserved;
    uint32_t src_port;
    uint32_t dst_port;
    uint32_t token;
    uint32_t opcode;
} GprHeader;
QEMU_BUILD_BUG_ON(sizeof(GprHeader) != 24);

#define GPR_DOMAIN_ADSP         2

/* Services */
#define PORT_APM                1
#define PORT_PRM                2
#define PORT_AMDB               3

enum {
    GPR_RSP_BASIC = 0x02001005,

    APM_GRAPH_OPEN = 0x01001000,
    APM_GRAPH_PREPARE = 0x01001001,
    APM_GRAPH_START = 0x01001002,
    APM_GRAPH_STOP = 0x01001003,
    APM_GRAPH_CLOSE = 0x01001004,
    APM_GRAPH_FLUSH = 0x01001005,
    APM_SET_CFG = 0x01001006,
    APM_GET_CFG = 0x01001007,
    APM_RSP_GET_CFG = 0x02001000,
    APM_REGISTER_CFG = 0x01001008,
    APM_DEREGISTER_CFG = 0x01001009,
    APM_MAP_REGIONS = 0x0100100c,
    APM_RSP_MAP_REGIONS = 0x02001001,
    APM_UNMAP_REGIONS = 0x0100100d,
    APM_REGISTER_EVENTS = 0x0100100e,
    APM_CLOSE_ALL = 0x01001013,
    APM_GET_SPF_STATE = 0x01001021,
    APM_RSP_GET_SPF_STATE = 0x02001007,
    APM_GRAPH_SUSPEND = 0x01001043,
    APM_MODULE_EVENT = 0x03001000,

    PRM_REQUEST_RESOURCE = 0x0100100f,
    PRM_RSP_REQUEST_RESOURCE = 0x02001002,
    PRM_RELEASE_RESOURCE = 0x01001010,
    PRM_RSP_RELEASE_RESOURCE = 0x02001003,

    AMDB_REGISTER_MODULES = 0x0100101e,
    AMDB_DEREGISTER_MODULES = 0x0100101f,
    AMDB_LOAD_MODULES = 0x01001020,
    AMDB_RSP_LOAD_MODULES = 0x02001008,
    AMDB_UNLOAD_MODULES = 0x01001022,

    WR_EP_MEDIA_FORMAT = 0x04001001,
    WR_EP_EOS = 0x04001002,
    WR_EP_RSP_EOS = 0x05001001,
    WR_EP_DATA_BUFFER = 0x0400100a,
    WR_EP_RSP_DATA_BUFFER = 0x05001004,
    RD_EP_DATA_BUFFER = 0x0400100b,
    RD_EP_RSP_DATA_BUFFER = 0x05001005,
};

/* Parameters which describe graphs */
enum {
    APM_PARAM_CONTAINER_CONFIG = 0x08001000,
    APM_PARAM_SUB_GRAPH_CONFIG = 0x08001001,
    APM_PARAM_MODULES_LIST = 0x08001002,
    APM_PARAM_MODULE_PROP = 0x08001003,
    APM_PARAM_MODULE_CONN = 0x08001004,
    APM_PARAM_SUB_GRAPH_LIST = 0x08001005,
};

#define FLAG_TIMESTAMP_VALID    0x80000000

/* The firmware must have limits, too */
#define MAX_PAYLOAD             (256 * KiB)
#define MAX_REGIONS             512
#define MAX_MODULES             512
#define MAX_LINKS               1024
#define MAX_BUFFERS             1024
#define MAX_EVENTS              256

/* Shared memory */

/*
 * The upper half of an address has bits of the stream ID for the SMMU, which
 * the "dma" memory region already stands for.
 */
static bool spf_translate(QcomSpfState *s, uint32_t handle, uint64_t addr,
                          uint32_t len, dma_addr_t *result)
{
    SpfRegion *r;

    QTAILQ_FOREACH(r, &s->regions, next) {
        uint32_t offset = r->offset_mode ? addr : (uint32_t)addr - r->base;

        if (r->handle == handle && offset < r->size &&
            len <= r->size - offset) {
            *result = r->base + offset;
            return true;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "spf: no shared memory: handle 0x%x "
                  "address 0x%" PRIx64 " size 0x%x\n", handle, addr, len);
    return false;
}

bool spf_read(QcomSpfState *s, uint32_t handle, uint64_t addr, void *data,
              uint32_t len)
{
    dma_addr_t dma;

    return len == 0 ||
           (spf_translate(s, handle, addr, len, &dma) &&
            dma_memory_read(&s->dma_as, dma, data, len,
                            MEMTXATTRS_UNSPECIFIED) == MEMTX_OK);
}

bool spf_write(QcomSpfState *s, uint32_t handle, uint64_t addr,
               const void *data, uint32_t len)
{
    dma_addr_t dma;

    return len == 0 ||
           (spf_translate(s, handle, addr, len, &dma) &&
            dma_memory_write(&s->dma_as, dma, data, len,
                             MEMTXATTRS_UNSPECIFIED) == MEMTX_OK);
}

/* Packets to the clients */

static void spf_send(QcomSpfState *s, const SpfClient *client, uint32_t port,
                     uint32_t opcode, const void *data, size_t len)
{
    g_autofree uint8_t *packet = g_malloc0(sizeof(GprHeader) + len);
    GprHeader header = {
        .size = cpu_to_le32(sizeof(header) / 4 << 4 |
                            (sizeof(header) + len) << 8),
        .dst_domain = client->domain,
        .src_domain = GPR_DOMAIN_ADSP,
        .src_port = cpu_to_le32(port),
        .dst_port = cpu_to_le32(client->port),
        .token = cpu_to_le32(client->token),
        .opcode = cpu_to_le32(opcode),
    };

    trace_qcom_spf_send(client->port, port, opcode, client->token, len);
    memcpy(packet, &header, sizeof(header));
    if (len) {
        memcpy(packet + sizeof(header), data, len);
    }
    s->send(s->send_opaque, packet, sizeof(header) + len);
}

static void spf_send_words(QcomSpfState *s, const SpfClient *client,
                           uint32_t port, uint32_t opcode,
                           const uint32_t *words, unsigned num)
{
    uint32_t data[16];

    assert(num <= ARRAY_SIZE(data));
    for (unsigned i = 0; i < num; i++) {
        data[i] = cpu_to_le32(words[i]);
    }
    spf_send(s, client, port, opcode, data, num * sizeof(data[0]));
}

void spf_raise_event(QcomSpfState *s, SpfModule *m, uint32_t id,
                     const void *data, uint32_t len)
{
    g_autofree uint8_t *payload = g_malloc0(8 + len);
    SpfEvent *e;

    stl_le_p(payload, id);
    stl_le_p(payload + 4, len);
    if (len) {
        memcpy(payload + 8, data, len);
    }
    QTAILQ_FOREACH(e, &s->events, next) {
        if (e->instance == m->instance && e->id == id) {
            spf_send(s, &e->client, m->instance, APM_MODULE_EVENT, payload,
                     8 + len);
        }
    }
}

/* Give a buffer back to its owner */
void spf_complete_buffer(QcomSpfState *s, SpfBuffer *b, uint32_t status)
{
    switch (b->type) {
    case SPF_BUFFER_WRITE:
        spf_send_words(s, &b->client, b->instance, WR_EP_RSP_DATA_BUFFER,
                       (uint32_t[]) {
                           b->addr, b->addr >> 32, b->handle, status,
                           b->metadata, b->metadata >> 32, b->metadata_handle,
                           SPF_OK,
                       }, 8);
        break;
    case SPF_BUFFER_FORMAT:
        spf_send_words(s, &b->client, b->instance, GPR_RSP_BASIC,
                       (uint32_t[]) { WR_EP_MEDIA_FORMAT, status }, 2);
        break;
    case SPF_BUFFER_EOS:
        /* 1: rendered, 2: dropped */
        spf_send_words(s, &b->client, b->instance, WR_EP_RSP_EOS,
                       (uint32_t[]) { b->instance, status == SPF_OK ? 1 : 2 },
                       2);
        break;
    case SPF_BUFFER_READ:
        spf_send_words(s, &b->client, b->instance, RD_EP_RSP_DATA_BUFFER,
                       (uint32_t[]) {
                           status, b->addr, b->addr >> 32, b->handle, b->done,
                           b->timestamp, b->timestamp >> 32,
                           b->timestamp_valid ? FLAG_TIMESTAMP_VALID : 0,
                           b->done ? 1 : 0, SPF_OK, b->metadata,
                           b->metadata >> 32, b->metadata_handle, 0,
                       }, 14);
        break;
    }
    QTAILQ_REMOVE(&s->buffers, b, next);
    g_free(b);
}

/* Graphs */

SpfModule *spf_find_module(QcomSpfState *s, uint32_t instance)
{
    SpfModule *m;

    QTAILQ_FOREACH(m, &s->modules, next) {
        if (m->instance == instance) {
            return m;
        }
    }
    return NULL;
}

static SpfSubgraph *find_subgraph(QcomSpfState *s, uint32_t id)
{
    SpfSubgraph *g;

    QTAILQ_FOREACH(g, &s->subgraphs, next) {
        if (g->id == id) {
            return g;
        }
    }
    return NULL;
}

bool spf_is_started(QcomSpfState *s, const SpfModule *m)
{
    SpfSubgraph *g = find_subgraph(s, m->subgraph);

    return g && g->started;
}

static void remove_link(QcomSpfState *s, SpfLink *l)
{
    QTAILQ_REMOVE(&s->links, l, next);
    g_free(l->block);
    g_free(l);
}

static void flush_module(QcomSpfState *s, SpfModule *m)
{
    SpfBuffer *b, *next;

    QTAILQ_FOREACH_SAFE(b, &s->buffers, next, next) {
        if (b->instance != m->instance) {
            continue;
        }
        if (b->type == SPF_BUFFER_FORMAT) {
            /* The stream keeps its format */
            m->format = b->format;
            spf_complete_buffer(s, b, SPF_OK);
        } else {
            spf_complete_buffer(s, b, b->type == SPF_BUFFER_EOS ? SPF_EFAILED
                                                                : SPF_OK);
        }
    }
}

static void remove_module(QcomSpfState *s, SpfModule *m)
{
    SpfLink *l, *next_link;
    SpfEvent *e, *next_event;

    flush_module(s, m);
    QTAILQ_FOREACH_SAFE(l, &s->links, next, next_link) {
        if (l->src == m->instance || l->dst == m->instance) {
            remove_link(s, l);
        }
    }
    QTAILQ_FOREACH_SAFE(e, &s->events, next, next_event) {
        if (e->instance == m->instance) {
            QTAILQ_REMOVE(&s->events, e, next);
            g_free(e);
        }
    }
    QTAILQ_REMOVE(&s->modules, m, next);
    g_free(m->history);
    g_free(m);
}

static void remove_subgraph(QcomSpfState *s, SpfSubgraph *g)
{
    SpfModule *m, *next;

    QTAILQ_FOREACH_SAFE(m, &s->modules, next, next) {
        if (m->subgraph == g->id) {
            remove_module(s, m);
        }
    }
    QTAILQ_REMOVE(&s->subgraphs, g, next);
    g_free(g);
}

static void close_all(QcomSpfState *s)
{
    while (!QTAILQ_EMPTY(&s->subgraphs)) {
        remove_subgraph(s, QTAILQ_FIRST(&s->subgraphs));
    }
    while (!QTAILQ_EMPTY(&s->regions)) {
        SpfRegion *r = QTAILQ_FIRST(&s->regions);

        QTAILQ_REMOVE(&s->regions, r, next);
        g_free(r);
    }
    spf_graph_update(s);
}

#define QTAILQ_COUNT(var, head, field) ({       \
    unsigned count_ = 0;                        \
    QTAILQ_FOREACH(var, head, field) {          \
        count_++;                               \
    }                                           \
    count_;                                     \
})

/* A list of 32-bit words */
typedef struct Reader {
    const uint8_t *data;
    uint32_t left;              /* bytes */
    bool error;
} Reader;

static uint32_t get(Reader *r)
{
    uint32_t value;

    if (r->left < 4) {
        r->error = true;
        return 0;
    }
    value = ldl_le_p(r->data);
    r->data += 4;
    r->left -= 4;
    return value;
}

static void skip(Reader *r, uint32_t len)
{
    if (r->left < len) {
        r->error = true;
        len = r->left;
    }
    r->data += len;
    r->left -= len;
}

static uint32_t open_subgraphs(QcomSpfState *s, Reader *r)
{
    uint32_t num = get(r);

    while (num-- && !r->error) {
        uint32_t id = get(r), num_props = get(r);

        while (num_props-- && !r->error) {
            get(r);
            skip(r, get(r));
        }
        if (find_subgraph(s, id)) {
            return SPF_EALREADY;
        }
        if (!r->error) {
            SpfSubgraph *g = g_new0(SpfSubgraph, 1);

            g->id = id;
            QTAILQ_INSERT_TAIL(&s->subgraphs, g, next);
        }
    }
    return r->error ? SPF_EBADPARAM : SPF_OK;
}

static uint32_t open_modules(QcomSpfState *s, Reader *r)
{
    uint32_t num = get(r);
    SpfModule *m;

    while (num-- && !r->error) {
        uint32_t subgraph = get(r), container = get(r), num_modules = get(r);

        while (num_modules-- && !r->error) {
            uint32_t id = get(r), instance = get(r);

            if (r->error) {
                break;
            }
            if (spf_find_module(s, instance)) {
                return SPF_EALREADY;
            }
            if (!find_subgraph(s, subgraph)) {
                return SPF_EBADPARAM;
            }
            if (QTAILQ_COUNT(m, &s->modules, next) >= MAX_MODULES) {
                return SPF_ENORESOURCE;
            }
            trace_qcom_spf_module(subgraph, container, id, instance);
            m = g_new0(SpfModule, 1);
            m->id = id;
            m->instance = instance;
            m->subgraph = subgraph;
            spf_init_module(m);
            QTAILQ_INSERT_TAIL(&s->modules, m, next);
        }
    }
    return r->error ? SPF_EBADPARAM : SPF_OK;
}

static uint32_t connect_modules(QcomSpfState *s, Reader *r, bool connect)
{
    uint32_t num = get(r);
    SpfLink *l, *next;

    while (num-- && !r->error) {
        SpfLink link = { };

        link.src = get(r);
        link.src_port = get(r);
        link.dst = get(r);
        link.dst_port = get(r);
        if (r->error) {
            break;
        }
        /* An input has one source */
        QTAILQ_FOREACH_SAFE(l, &s->links, next, next) {
            if (l->dst == link.dst && l->dst_port == link.dst_port) {
                remove_link(s, l);
            }
        }
        if (!connect) {
            continue;
        }
        if (!spf_find_module(s, link.src) || !spf_find_module(s, link.dst)) {
            return SPF_EBADPARAM;
        }
        if (QTAILQ_COUNT(l, &s->links, next) >= MAX_LINKS) {
            return SPF_ENORESOURCE;
        }
        trace_qcom_spf_connect(link.src, link.src_port, link.dst,
                               link.dst_port);
        l = g_new0(SpfLink, 1);
        *l = link;
        l->tick = -1;
        l->block = g_new0(SpfBlock, 1);
        QTAILQ_INSERT_TAIL(&s->links, l, next);
    }
    return r->error ? SPF_EBADPARAM : SPF_OK;
}

static uint32_t manage_subgraph(QcomSpfState *s, uint32_t opcode, uint32_t id)
{
    SpfSubgraph *g = find_subgraph(s, id);
    SpfModule *m;

    if (!g) {
        return SPF_EBADPARAM;
    }
    trace_qcom_spf_subgraph(id, opcode);
    switch (opcode) {
    case APM_GRAPH_PREPARE:
        break;
    case APM_GRAPH_START:
        g->started = true;
        QTAILQ_FOREACH(m, &s->modules, next) {
            if (m->subgraph == id) {
                m->session_us = 0;
                m->session_end_us = 0;
                m->ring_index = 0;
            }
        }
        break;
    case APM_GRAPH_STOP:
    case APM_GRAPH_SUSPEND:
        g->started = false;
        /* fall through */
    case APM_GRAPH_FLUSH:
        if (opcode != APM_GRAPH_SUSPEND) {
            QTAILQ_FOREACH(m, &s->modules, next) {
                if (m->subgraph == id) {
                    flush_module(s, m);
                }
            }
        }
        break;
    case APM_GRAPH_CLOSE:
        remove_subgraph(s, g);
        break;
    }
    return SPF_OK;
}

static uint32_t apm_set_param(QcomSpfState *s, uint32_t opcode, uint32_t id,
                              const uint8_t *data, uint32_t len)
{
    Reader r = { data, len };
    uint32_t num, result = SPF_OK;

    switch (id) {
    case APM_PARAM_SUB_GRAPH_CONFIG:
        return opcode == APM_GRAPH_OPEN ? open_subgraphs(s, &r) : SPF_OK;
    case APM_PARAM_MODULES_LIST:
        return opcode == APM_GRAPH_OPEN ? open_modules(s, &r) : SPF_OK;
    case APM_PARAM_MODULE_CONN:
        return opcode == APM_GRAPH_OPEN || opcode == APM_GRAPH_CLOSE ?
               connect_modules(s, &r, opcode == APM_GRAPH_OPEN) : SPF_OK;
    case APM_PARAM_SUB_GRAPH_LIST:
        num = get(&r);
        while (num-- && !r.error) {
            uint32_t g = get(&r);
            uint32_t ret = r.error ? SPF_EBADPARAM
                                   : manage_subgraph(s, opcode, g);

            result = result ?: ret;
        }
        return result;
    default:
        /* Containers and properties tell how to schedule and allocate */
        return SPF_OK;
    }
}

/* A parameter for an instance of a module */
typedef struct Param {
    uint32_t instance;
    uint32_t id;
    uint32_t size;
    uint32_t error;             /* or other fields for events */
    const uint8_t *data;
} Param;

static bool next_param(Reader *r, Param *p)
{
    if (r->left < 16) {
        return false;
    }
    p->instance = get(r);
    p->id = get(r);
    p->size = get(r);
    p->error = get(r);
    p->data = r->data;
    if (p->size > r->left) {
        r->error = true;
        return false;
    }
    skip(r, MIN(ROUND_UP(p->size, 8), r->left));
    return true;
}

static uint32_t set_params(QcomSpfState *s, uint32_t opcode,
                           const uint8_t *data, uint32_t len)
{
    Reader r = { data, len };
    uint32_t result = SPF_OK;
    Param p;

    while (next_param(&r, &p)) {
        uint32_t ret;

        trace_qcom_spf_param(opcode, p.instance, p.id, p.size);
        if (p.instance == PORT_APM) {
            ret = apm_set_param(s, opcode, p.id, p.data, p.size);
        } else {
            SpfModule *m = spf_find_module(s, p.instance);

            ret = !m ? SPF_EBADPARAM :
                  opcode == APM_DEREGISTER_CFG ? SPF_OK :
                  spf_set_param(s, m, p.id, p.data, p.size);
        }
        if (ret != SPF_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "spf: command 0x%x: module 0x%x "
                          "parameter 0x%x size %u: error %u\n", opcode,
                          p.instance, p.id, p.size, ret);
            result = result ?: ret;
        }
    }
    return r.error ? SPF_EBADPARAM : result;
}

/* Fills in the values */
static uint32_t get_params(QcomSpfState *s, uint8_t *data, uint32_t len)
{
    Reader r = { data, len };
    uint32_t result = SPF_OK;
    Param p;

    while (next_param(&r, &p)) {
        uint8_t *value = data + (p.data - data);
        SpfModule *m = spf_find_module(s, p.instance);
        uint32_t size = 0, error = m ? SPF_EUNSUPPORTED : SPF_EBADPARAM;

        trace_qcom_spf_param(APM_GET_CFG, p.instance, p.id, p.size);
        memset(value, 0, p.size);
        if (m) {
            size = spf_get_param(s, m, p.id, value, p.size);
        }
        if (size) {
            error = SPF_OK;
            stl_le_p(value - 8, size);
        } else {
            qemu_log_mask(LOG_UNIMP, "spf: can't read parameter 0x%x of "
                          "module 0x%x\n", p.id, p.instance);
            result = SPF_EFAILED;
        }
        stl_le_p(value - 4, error);
    }
    return r.error ? SPF_EBADPARAM : result;
}

static uint32_t register_events(QcomSpfState *s, const SpfClient *client,
                                const uint8_t *data, uint32_t len)
{
    Reader r = { data, len };

    while (r.left >= 24) {
        uint32_t instance = get(&r), id = get(&r), enable = get(&r);
        SpfModule *m = spf_find_module(s, instance);
        uint32_t size;
        const uint8_t *config;
        SpfEvent *e, *next;

        get(&r);                /* error code */
        size = get(&r);
        get(&r);                /* reserved */
        config = r.data;
        if (!m || size > r.left) {
            return SPF_EBADPARAM;
        }
        skip(&r, MIN(ROUND_UP(size, 8), r.left));
        trace_qcom_spf_event(instance, id, enable);
        QTAILQ_FOREACH_SAFE(e, &s->events, next, next) {
            if (e->instance == instance && e->id == id &&
                e->client.port == client->port &&
                e->client.domain == client->domain) {
                QTAILQ_REMOVE(&s->events, e, next);
                g_free(e);
            }
        }
        if (enable) {
            uint32_t ret = spf_event_config(m, id, config, size);

            if (ret != SPF_OK) {
                return ret;
            }
            if (QTAILQ_COUNT(e, &s->events, next) >= MAX_EVENTS) {
                return SPF_ENORESOURCE;
            }
            e = g_new0(SpfEvent, 1);
            e->instance = instance;
            e->id = id;
            e->client = *client;
            QTAILQ_INSERT_TAIL(&s->events, e, next);
        }
    }
    return SPF_OK;
}

static void map_regions(QcomSpfState *s, const SpfClient *client,
                        const uint8_t *data, uint32_t len)
{
    Reader r = { data, len };
    uint32_t num = get(&r) >> 16, flags = get(&r);
    uint32_t handle = s->next_handle++;
    SpfRegion *region;

    while (num--) {
        uint32_t base = get(&r), size;

        get(&r);
        size = get(&r);
        if (r.error || !size || base + size - 1 < base ||
            QTAILQ_COUNT(region, &s->regions, next) >= MAX_REGIONS) {
            spf_send_words(s, client, PORT_APM, GPR_RSP_BASIC,
                           (uint32_t[]) { APM_MAP_REGIONS, SPF_EFAILED }, 2);
            return;
        }
        trace_qcom_spf_map(handle, base, size, flags);
        region = g_new0(SpfRegion, 1);
        region->handle = handle;
        region->base = base;
        region->size = size;
        region->offset_mode = extract32(flags, 2, 1);
        QTAILQ_INSERT_TAIL(&s->regions, region, next);
    }
    spf_send_words(s, client, PORT_APM, APM_RSP_MAP_REGIONS,
                   (uint32_t[]) { handle }, 1);
}

static uint32_t unmap_regions(QcomSpfState *s, uint32_t handle)
{
    uint32_t result = SPF_EHANDLE;
    SpfRegion *r, *next;

    QTAILQ_FOREACH_SAFE(r, &s->regions, next, next) {
        if (r->handle == handle) {
            QTAILQ_REMOVE(&s->regions, r, next);
            g_free(r);
            result = SPF_OK;
        }
    }
    return result;
}

/*
 * Commands have their data in shared memory, or in the packet. Make a copy,
 * because the client can modify the memory at any time.
 */
static uint8_t *get_payload(QcomSpfState *s, const uint8_t *data, uint32_t len,
                            uint32_t *size)
{
    g_autofree uint8_t *payload = NULL;
    uint32_t handle;

    if (len < 16) {
        return NULL;
    }
    handle = ldl_le_p(data + 8);
    *size = ldl_le_p(data + 12);
    if (*size > (handle ? MAX_PAYLOAD : len - 16)) {
        return NULL;
    }
    payload = g_malloc0(*size + 1);
    if (!handle) {
        memcpy(payload, data + 16, *size);
    } else if (!spf_read(s, handle, ldq_le_p(data), payload, *size)) {
        return NULL;
    }
    return g_steal_pointer(&payload);
}

static void get_config(QcomSpfState *s, const SpfClient *client, uint32_t port,
                       const uint8_t *data, uint8_t *payload, uint32_t size)
{
    uint32_t handle = ldl_le_p(data + 8);
    uint32_t status = get_params(s, payload, size);

    if (handle) {
        if (!spf_write(s, handle, ldq_le_p(data), payload, size)) {
            status = SPF_EFAILED;
        }
        spf_send_words(s, client, port, APM_RSP_GET_CFG,
                       (uint32_t[]) { status }, 1);
    } else {
        g_autofree uint8_t *response = g_malloc0(4 + size);

        stl_le_p(response, status);
        memcpy(response + 4, payload, size);
        spf_send(s, client, port, APM_RSP_GET_CFG, response, 4 + size);
    }
}

/* Returns the status for a basic response, or -1 if there was another one */
static int apm_command(QcomSpfState *s, const SpfClient *client, uint32_t port,
                       uint32_t opcode, const uint8_t *data, uint32_t len)
{
    g_autofree uint8_t *payload = NULL;
    uint32_t size, status;

    switch (opcode) {
    case APM_GET_SPF_STATE:
        spf_send_words(s, client, port, APM_RSP_GET_SPF_STATE,
                       (uint32_t[]) { 1 }, 1);
        return -1;
    case APM_CLOSE_ALL:
        close_all(s);
        return SPF_OK;
    case APM_MAP_REGIONS:
        map_regions(s, client, data, len);
        return -1;
    case APM_UNMAP_REGIONS:
        return len < 4 ? SPF_EBADPARAM : unmap_regions(s, ldl_le_p(data));
    case APM_GRAPH_OPEN:
    case APM_GRAPH_PREPARE:
    case APM_GRAPH_START:
    case APM_GRAPH_STOP:
    case APM_GRAPH_CLOSE:
    case APM_GRAPH_FLUSH:
    case APM_GRAPH_SUSPEND:
    case APM_SET_CFG:
    case APM_REGISTER_CFG:
    case APM_DEREGISTER_CFG:
        payload = get_payload(s, data, len, &size);
        if (!payload) {
            return SPF_EBADPARAM;
        }
        status = set_params(s, opcode, payload, size);
        spf_graph_update(s);
        return status;
    case APM_GET_CFG:
        payload = get_payload(s, data, len, &size);
        if (!payload) {
            return SPF_EBADPARAM;
        }
        get_config(s, client, port, data, payload, size);
        return -1;
    case APM_REGISTER_EVENTS:
        payload = get_payload(s, data, len, &size);
        return payload ? register_events(s, client, payload, size)
                       : SPF_EBADPARAM;
    default:
        qemu_log_mask(LOG_UNIMP, "spf: command 0x%x\n", opcode);
        return SPF_EUNSUPPORTED;
    }
}

/* All clocks always run */
static int prm_command(QcomSpfState *s, const SpfClient *client,
                       uint32_t opcode, const uint8_t *data, uint32_t len)
{
    bool request = opcode == PRM_REQUEST_RESOURCE;

    if (!request && opcode != PRM_RELEASE_RESOURCE) {
        qemu_log_mask(LOG_UNIMP, "spf: resource command 0x%x\n", opcode);
        return SPF_EUNSUPPORTED;
    }
    if (len < 32) {
        return SPF_EBADPARAM;
    }
    trace_qcom_spf_resource(request, ldl_le_p(data + 20));
    spf_send_words(s, client, PORT_PRM,
                   request ? PRM_RSP_REQUEST_RESOURCE
                           : PRM_RSP_RELEASE_RESOURCE,
                   (uint32_t[]) { ldl_le_p(data + 20), SPF_OK }, 2);
    return -1;
}

static int amdb_command(QcomSpfState *s, const SpfClient *client,
                        uint32_t opcode, const uint8_t *data, uint32_t len)
{
    g_autofree uint8_t *payload = NULL;
    uint32_t size;

    switch (opcode) {
    case AMDB_REGISTER_MODULES:
    case AMDB_DEREGISTER_MODULES:
    case AMDB_UNLOAD_MODULES:
        return SPF_OK;
    case AMDB_LOAD_MODULES:
        payload = get_payload(s, data, len, &size);
        if (!payload || size < 12) {
            return SPF_EBADPARAM;
        }
        /* The response has handles next to the IDs. Use the IDs for them. */
        stl_le_p(payload + 4, SPF_OK);
        for (uint32_t i = 12; i + 12 <= size; i += 12) {
            trace_qcom_spf_load(ldl_le_p(payload + i));
            stl_le_p(payload + i + 4, ldl_le_p(payload + i));
        }
        spf_send(s, client, PORT_AMDB, AMDB_RSP_LOAD_MODULES, payload, size);
        return -1;
    default:
        qemu_log_mask(LOG_UNIMP, "spf: module database command 0x%x\n",
                      opcode);
        return SPF_EUNSUPPORTED;
    }
}

static int data_command(QcomSpfState *s, const SpfClient *client,
                        uint32_t port, uint32_t opcode, const uint8_t *data,
                        uint32_t len)
{
    SpfModule *m = spf_find_module(s, port);
    SpfBuffer *b;

    if (!m || QTAILQ_COUNT(b, &s->buffers, next) >= MAX_BUFFERS) {
        return SPF_EFAILED;
    }
    b = g_new0(SpfBuffer, 1);
    b->instance = port;
    b->client = *client;
    switch (opcode) {
    case WR_EP_DATA_BUFFER:
        if (len < 44) {
            goto bad;
        }
        b->type = SPF_BUFFER_WRITE;
        b->addr = ldq_le_p(data);
        b->handle = ldl_le_p(data + 8);
        b->size = ldl_le_p(data + 12);
        b->timestamp = ldq_le_p(data + 16);
        b->timestamp_valid = ldl_le_p(data + 24) & FLAG_TIMESTAMP_VALID;
        b->metadata = ldq_le_p(data + 28);
        b->metadata_handle = ldl_le_p(data + 36);
        break;
    case RD_EP_DATA_BUFFER:
        if (len < 32) {
            goto bad;
        }
        b->type = SPF_BUFFER_READ;
        b->addr = ldq_le_p(data);
        b->handle = ldl_le_p(data + 8);
        b->size = ldl_le_p(data + 12);
        b->metadata = ldq_le_p(data + 16);
        b->metadata_handle = ldl_le_p(data + 24);
        break;
    case WR_EP_MEDIA_FORMAT:
        b->type = SPF_BUFFER_FORMAT;
        if (!spf_parse_media_format(&b->format, data, len)) {
            goto bad;
        }
        break;
    case WR_EP_EOS:
        b->type = SPF_BUFFER_EOS;
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "spf: data command 0x%x\n", opcode);
        g_free(b);
        return SPF_EUNSUPPORTED;
    }
    trace_qcom_spf_buffer(port, b->type, client->token, b->size);
    QTAILQ_INSERT_TAIL(&s->buffers, b, next);
    return -1;

bad:
    g_free(b);
    return SPF_EBADPARAM;
}

void qcom_spf_receive(QcomSpfState *s, const uint8_t *packet, size_t len)
{
    GprHeader header;
    SpfClient client;
    const uint8_t *data = packet + sizeof(header);
    uint32_t port, opcode, size;
    int status;

    if (len < sizeof(header)) {
        return;
    }
    memcpy(&header, packet, sizeof(header));
    size = le32_to_cpu(header.size);
    if (extract32(size, 4, 4) * 4 != sizeof(header) || size >> 8 > len ||
        size >> 8 < sizeof(header)) {
        qemu_log_mask(LOG_GUEST_ERROR, "spf: bad packet header 0x%x\n", size);
        return;
    }
    client.domain = header.src_domain;
    client.port = le32_to_cpu(header.src_port);
    client.token = le32_to_cpu(header.token);
    port = le32_to_cpu(header.dst_port);
    opcode = le32_to_cpu(header.opcode);
    len = (size >> 8) - sizeof(header);
    trace_qcom_spf_receive(client.port, port, opcode, client.token, len);

    if (opcode >> 24 == 4) {
        status = data_command(s, &client, port, opcode, data, len);
    } else if (opcode >> 24 != 1) {
        /* Not a command */
        return;
    } else if (port == PORT_PRM) {
        status = prm_command(s, &client, opcode, data, len);
    } else if (port == PORT_AMDB && opcode != APM_GET_SPF_STATE) {
        status = amdb_command(s, &client, opcode, data, len);
    } else {
        /* Parameters can go to the module itself */
        status = apm_command(s, &client, port, opcode, data, len);
    }
    if (status >= 0) {
        spf_send_words(s, &client, port, GPR_RSP_BASIC,
                       (uint32_t[]) { opcode, status }, 2);
    }
}

static void discard(void *opaque, const void *packet, size_t len)
{
}

void qcom_spf_stop(QcomSpfState *s)
{
    void (*send)(void *opaque, const void *packet, size_t len) = s->send;

    /* Nobody is told about buffers which were in use */
    s->send = discard;
    close_all(s);
    s->send = send;
    s->next_handle = 0x1000;
}

static void spf_instance_init(Object *obj)
{
    QcomSpfState *s = QCOM_SPF(obj);

    QTAILQ_INIT(&s->regions);
    QTAILQ_INIT(&s->subgraphs);
    QTAILQ_INIT(&s->modules);
    QTAILQ_INIT(&s->links);
    QTAILQ_INIT(&s->events);
    QTAILQ_INIT(&s->buffers);
    s->send = discard;
}

static void spf_realize(DeviceState *dev, Error **errp)
{
    QcomSpfState *s = QCOM_SPF(dev);

    if (!s->dma_mr) {
        error_setg(errp, "the property 'dma' must be set");
        return;
    }
    if (!audio_be_check(&s->audio_be, errp)) {
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, "spf-dma");
    spf_graph_init(s);
    qcom_spf_stop(s);
}

static void spf_unrealize(DeviceState *dev)
{
    QcomSpfState *s = QCOM_SPF(dev);

    qcom_spf_stop(s);
    spf_graph_finalize(s);
    address_space_destroy(&s->dma_as);
}

static const VMStateDescription vmstate_format = {
    .name = "qcom-spf/format",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(pcm, SpfFormat),
        VMSTATE_UINT32(rate, SpfFormat),
        VMSTATE_UINT16(channels, SpfFormat),
        VMSTATE_UINT16(bits, SpfFormat),
        VMSTATE_UINT16(q, SpfFormat),
        VMSTATE_BOOL(planar, SpfFormat),
        VMSTATE_UINT8_ARRAY(map, SpfFormat, SPF_MAX_CHANNELS),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_client = {
    .name = "qcom-spf/client",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(port, SpfClient),
        VMSTATE_UINT32(token, SpfClient),
        VMSTATE_UINT8(domain, SpfClient),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_region = {
    .name = "qcom-spf/region",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(handle, SpfRegion),
        VMSTATE_UINT32(base, SpfRegion),
        VMSTATE_UINT32(size, SpfRegion),
        VMSTATE_BOOL(offset_mode, SpfRegion),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_subgraph = {
    .name = "qcom-spf/subgraph",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(id, SpfSubgraph),
        VMSTATE_BOOL(started, SpfSubgraph),
        VMSTATE_END_OF_LIST()
    }
};

static bool module_post_load(void *opaque, int version_id, Error **errp)
{
    SpfModule *m = opaque;

    for (int i = 0; i < ARRAY_SIZE(m->config); i++) {
        if (m->config_len[i] > SPF_CONFIG_WORDS) {
            error_setg(errp, "invalid length of a parameter");
            return false;
        }
    }
    if (m->format.channels > SPF_MAX_CHANNELS ||
        m->format.rate > SPF_MAX_RATE ||
        m->num_watermarks > SPF_NUM_WATERMARKS) {
        error_setg(errp, "invalid format of a module");
        return false;
    }
    return true;
}

static const VMStateDescription vmstate_module = {
    .name = "qcom-spf/module",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load_errp = module_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(instance, SpfModule),
        VMSTATE_UINT32(id, SpfModule),
        VMSTATE_UINT32(subgraph, SpfModule),
        VMSTATE_STRUCT(format, SpfModule, 1, vmstate_format, SpfFormat),
        VMSTATE_UINT32_ARRAY(interface, SpfModule, 2),
        VMSTATE_UINT32_ARRAY(config_len, SpfModule, 2),
        VMSTATE_UINT32_2DARRAY(config, SpfModule, 2, SPF_CONFIG_WORDS),
        VMSTATE_UINT32(gain, SpfModule),
        VMSTATE_UINT32_ARRAY(channel_gain, SpfModule, SPF_MAX_CHANNELS * 2),
        VMSTATE_BOOL(mute, SpfModule),
        VMSTATE_UINT32(channel_mute, SpfModule),
        VMSTATE_BOOL(paused, SpfModule),
        VMSTATE_UINT64(ring, SpfModule),
        VMSTATE_UINT64(position, SpfModule),
        VMSTATE_UINT32(ring_handle, SpfModule),
        VMSTATE_UINT32(position_handle, SpfModule),
        VMSTATE_UINT32(ring_size, SpfModule),
        VMSTATE_UINT32(ring_index, SpfModule),
        VMSTATE_UINT32(num_watermarks, SpfModule),
        VMSTATE_UINT32_ARRAY(watermark, SpfModule, SPF_NUM_WATERMARKS),
        VMSTATE_UINT64(session_us, SpfModule),
        VMSTATE_UINT64(session_end_us, SpfModule),
        VMSTATE_END_OF_LIST()
    }
};

static int link_post_load(void *opaque, int version_id)
{
    SpfLink *l = opaque;

    l->tick = -1;
    l->block = g_new0(SpfBlock, 1);
    return 0;
}

static const VMStateDescription vmstate_link = {
    .name = "qcom-spf/link",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = link_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(src, SpfLink),
        VMSTATE_UINT32(src_port, SpfLink),
        VMSTATE_UINT32(dst, SpfLink),
        VMSTATE_UINT32(dst_port, SpfLink),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_event = {
    .name = "qcom-spf/event",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(instance, SpfEvent),
        VMSTATE_UINT32(id, SpfEvent),
        VMSTATE_STRUCT(client, SpfEvent, 1, vmstate_client, SpfClient),
        VMSTATE_END_OF_LIST()
    }
};

static bool buffer_post_load(void *opaque, int version_id, Error **errp)
{
    SpfBuffer *b = opaque;

    if (b->done > b->size || b->format.channels > SPF_MAX_CHANNELS ||
        b->format.rate > SPF_MAX_RATE) {
        error_setg(errp, "invalid sound buffer");
        return false;
    }
    return true;
}

static const VMStateDescription vmstate_buffer = {
    .name = "qcom-spf/buffer",
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load_errp = buffer_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(instance, SpfBuffer),
        VMSTATE_UINT32(type, SpfBuffer),
        VMSTATE_STRUCT(client, SpfBuffer, 1, vmstate_client, SpfClient),
        VMSTATE_UINT64(addr, SpfBuffer),
        VMSTATE_UINT64(metadata, SpfBuffer),
        VMSTATE_UINT32(handle, SpfBuffer),
        VMSTATE_UINT32(metadata_handle, SpfBuffer),
        VMSTATE_UINT32(size, SpfBuffer),
        VMSTATE_UINT32(done, SpfBuffer),
        VMSTATE_UINT64(timestamp, SpfBuffer),
        VMSTATE_BOOL(timestamp_valid, SpfBuffer),
        VMSTATE_STRUCT(format, SpfBuffer, 1, vmstate_format, SpfFormat),
        VMSTATE_END_OF_LIST()
    }
};

/* Loading adds to the lists */
static int spf_pre_load(void *opaque)
{
    qcom_spf_stop(opaque);
    return 0;
}

/* The sound which the host has yet to play isn't a part of the state */
static const VMStateDescription vmstate_spf = {
    .name = TYPE_QCOM_SPF,
    .version_id = 1,
    .minimum_version_id = 1,
    .pre_load = spf_pre_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(next_handle, QcomSpfState),
        VMSTATE_QTAILQ_V(regions, QcomSpfState, 1, vmstate_region, SpfRegion,
                         next),
        VMSTATE_QTAILQ_V(subgraphs, QcomSpfState, 1, vmstate_subgraph,
                         SpfSubgraph, next),
        VMSTATE_QTAILQ_V(modules, QcomSpfState, 1, vmstate_module, SpfModule,
                         next),
        VMSTATE_QTAILQ_V(links, QcomSpfState, 1, vmstate_link, SpfLink, next),
        VMSTATE_QTAILQ_V(events, QcomSpfState, 1, vmstate_event, SpfEvent,
                         next),
        VMSTATE_QTAILQ_V(buffers, QcomSpfState, 1, vmstate_buffer, SpfBuffer,
                         next),
        VMSTATE_TIMER(timer, QcomSpfState),
        VMSTATE_UINT64(tick, QcomSpfState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property spf_properties[] = {
    DEFINE_PROP_LINK("dma", QcomSpfState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_AUDIO_PROPERTIES(QcomSpfState, audio_be),
};

static void spf_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = spf_realize;
    dc->unrealize = spf_unrealize;
    dc->vmsd = &vmstate_spf;
    device_class_set_props(dc, spf_properties);
    set_bit(DEVICE_CATEGORY_SOUND, dc->categories);
}

static const TypeInfo spf_types[] = {
    {
        .name = TYPE_QCOM_SPF,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(QcomSpfState),
        .instance_init = spf_instance_init,
        .class_init = spf_class_init,
    },
};
DEFINE_TYPES(spf_types)
