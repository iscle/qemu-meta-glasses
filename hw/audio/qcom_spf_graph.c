/*
 * Qualcomm signal processing framework (SPF): modules of the graphs
 *
 * A graph leads sound from sources (memory of a client, or an interface for
 * sound) to sinks. Every tick, each sink takes the sound of the tick from its
 * input, which in turn takes it from the module before, and so on.
 *
 * The model has the modules which are necessary to get the sound right:
 * conversion of formats, mixing, routing of channels, and volume. Others, for
 * example for equalizers, limiters, and noise reduction, pass the sound on
 * unchanged. Compressed formats aren't modeled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include <math.h>
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qcom_spf_internal.h"
#include "trace.h"

enum ModuleKind {
    PASS,
    WRITE_EP,                   /* buffers from a client */
    READ_EP,                    /* buffers to a client */
    PULL_RING,                  /* ring buffer from a client */
    PUSH_RING,                  /* ring buffer to a client */
    INTERFACE_SOURCE,
    INTERFACE_SINK,
    CONVERT,                    /* rate, channels, width */
    MIX,
    ROUTE,                      /* of single channels */
    PAIRS,                      /* one output for every input */
    VOLUME,
    PAUSE,
    RENDERER,                   /* keeps the time of a stream */
};

static const struct {
    uint32_t id;
    enum ModuleKind kind;
} kinds[] = {
    { 0x07001000, WRITE_EP },
    { 0x07001001, READ_EP },
    { 0x07001002, VOLUME },             /* gain */
    { 0x07001003, CONVERT },            /* PCM converter */
    { 0x07001004, CONVERT },            /* PCM encoder */
    { 0x07001005, CONVERT },            /* PCM decoder */
    { 0x07001006, PULL_RING },
    { 0x07001007, PUSH_RING },
    { 0x0700100a, INTERFACE_SINK },     /* I2S */
    { 0x0700100b, INTERFACE_SOURCE },
    { 0x0700100c, INTERFACE_SINK },     /* PCM */
    { 0x0700100d, INTERFACE_SOURCE },
    { 0x0700100e, INTERFACE_SINK },     /* TDM */
    { 0x0700100f, INTERFACE_SOURCE },
    { 0x07001010, MIX },
    { 0x07001013, CONVERT },            /* channel mixer */
    { 0x07001015, CONVERT },            /* media format converter */
    { 0x07001016, CONVERT },            /* resamplers */
    { 0x07001018, CONVERT },
    { 0x07001019, PAUSE },
    { 0x0700101b, VOLUME },
    { 0x07001023, INTERFACE_SINK },     /* codec DMA */
    { 0x07001024, INTERFACE_SOURCE },
    { 0x07001029, INTERFACE_SINK },     /* SLIMbus */
    { 0x0700102a, INTERFACE_SOURCE },
    { 0x07001032, RENDERER },
    { 0x07001038, PAIRS },              /* sync */
    { 0x0700103c, PAIRS },              /* smart sync */
    { 0x0700104f, INTERFACE_SINK },     /* USB */
    { 0x07001050, INTERFACE_SOURCE },
    { 0x07001065, INTERFACE_SINK },     /* proxy ports */
    { 0x0700106b, INTERFACE_SOURCE },
    { 0x07001069, INTERFACE_SINK },     /* DisplayPort */
    { 0x07001098, ROUTE },
};

#define MODULE_TDM_SINK         0x0700100e
#define MODULE_TDM_SOURCE       0x0700100f

/* Parameters of modules */
enum {
    PARAM_GAIN = 0x08001006,
    PARAM_PCM_OUTPUT_FORMAT = 0x08001008,
    PARAM_RING = 0x0800100a,
    PARAM_MEDIA_FORMAT = 0x0800100c,
    PARAM_EP_FORMAT = 0x08001017,
    PARAM_TDM_INTERFACE = 0x0800101b,
    EVENT_WATERMARK = 0x0800101c,
    PARAM_CHANNEL_MIXER = 0x0800101f,
    PARAM_CONVERTER_FORMAT = 0x08001024,
    PARAM_PAUSE = 0x0800102e,
    PARAM_RESUME = 0x0800102f,
    PARAM_MASTER_GAIN = 0x08001035,
    PARAM_MASTER_MUTE = 0x08001036,
    PARAM_CHANNEL_GAIN = 0x08001038,
    PARAM_CHANNEL_MUTE = 0x08001039,
    EVENT_PAUSED = 0x0800103f,
    EVENT_RESUMED = 0x08001043,
    PARAM_SESSION_TIME = 0x0800113d,
    PARAM_ROUTES = 0x080011bd,
    PARAM_ROUTE_FORMATS = 0x080011be,
};

#define DATA_FORMAT_FIXED_POINT 1
#define MEDIA_FORMAT_PCM        0x09001000
#define PCM_INTERLEAVED         1

#define UNITY_Q13               (1 << 13)
#define UNITY_Q14               (1 << 14)
#define UNITY_Q28               (1 << 28)

/* Indices of raw parameters in SpfModule */
enum { CONFIG_MIXER = 0, CONFIG_ROUTES = 0, CONFIG_ROUTE_FORMATS = 1 };

/*
 * The time-division multiplexed (TDM) interface to the companion chip of the
 * glasses, which has the loudspeakers and microphones
 */
#define TDM_TYPE_RXTX           1
#define TDM_PRIMARY             0

#define TICK_NS                 (NANOSECONDS_PER_SECOND / SPF_TICKS_PER_SECOND)
#define TICK_US                 (1000000 / SPF_TICKS_PER_SECOND)
#define MAX_TICKS_BEHIND        50

/* The sound of one tick, as it is in memory */
#define SCRATCH_SIZE            (SPF_MAX_FRAMES * SPF_MAX_CHANNELS * 4)

#define HOST_RATE               48000
#define SPEAKER_FRAME           4       /* bytes */
#define MICROPHONE_FRAME        2
#define HOST_FIFO_SECONDS       10
/* With less than this, the host's sound could have gaps */
#define HOST_LATENCY_FRAMES     (HOST_RATE / 25)
#define HOST_MAX_LATENCY_FRAMES (HOST_RATE / 4)
#define END_OF_SOUND_FRAMES     (HOST_RATE / 5)

static float filter[SPF_FILTER_LOBES * 256 + 2];

static enum ModuleKind kind_of(const SpfModule *m)
{
    for (size_t i = 0; i < ARRAY_SIZE(kinds); i++) {
        if (kinds[i].id == m->id) {
            return kinds[i].kind;
        }
    }
    return PASS;
}

static bool is_sink(const SpfModule *m)
{
    enum ModuleKind kind = kind_of(m);

    return kind == READ_EP || kind == PUSH_RING || kind == INTERFACE_SINK;
}

/* The number of samples before a tick */
static uint64_t samples_at(uint64_t tick, uint32_t rate)
{
    return tick * rate / SPF_TICKS_PER_SECOND;
}

static unsigned samples_in_tick(QcomSpfState *s, uint32_t rate)
{
    return samples_at(s->tick + 1, rate) - samples_at(s->tick, rate);
}

static void default_map(SpfFormat *f)
{
    for (int i = 0; i < SPF_MAX_CHANNELS; i++) {
        f->map[i] = i + 1;
    }
}

/* Samples in memory */

static unsigned sample_size(const SpfFormat *f)
{
    return f->bits == 24 ? 3 : f->bits == 32 ? 4 : 2;
}

static float decode_sample(const uint8_t *p, const SpfFormat *f)
{
    int32_t value;

    switch (sample_size(f)) {
    case 2:
        value = (int16_t)lduw_le_p(p);
        break;
    case 3:
        value = sextract32(p[0] | p[1] << 8 | p[2] << 16, 0, 24);
        break;
    default:
        value = ldl_le_p(p);
        break;
    }
    return value / (float)(1u << f->q);
}

static void encode_sample(uint8_t *p, const SpfFormat *f, float sample)
{
    double scale = 1u << f->q;
    int32_t value = lrint(MIN(MAX(sample, -1.0) * scale, scale - 1));

    switch (sample_size(f)) {
    case 2:
        stw_le_p(p, value);
        break;
    case 3:
        stw_le_p(p, value);
        p[2] = value >> 16;
        break;
    default:
        stl_le_p(p, value);
        break;
    }
}

static void complete_format(SpfFormat *f)
{
    f->bits = f->bits ?: 16;
    f->q = f->q ?: f->bits - 1;
}

/* Streams from and to clients */

static SpfBuffer *first_buffer(QcomSpfState *s, SpfModule *m)
{
    SpfBuffer *b;

    QTAILQ_FOREACH(b, &s->buffers, next) {
        if (b->instance == m->instance) {
            return b;
        }
    }
    return NULL;
}

static void start_block(QcomSpfState *s, SpfBlock *block, const SpfFormat *f)
{
    block->format = *f;
    if (!block->format.pcm || !block->format.rate ||
        !block->format.channels) {
        block->format.rate = HOST_RATE;
        block->format.channels = 2;
        default_map(&block->format);
    }
    complete_format(&block->format);
    block->frames = samples_in_tick(s, block->format.rate);
    for (int c = 0; c < block->format.channels; c++) {
        memset(block->data[c], 0, block->frames * sizeof(block->data[c][0]));
    }
}

static void decode_frames(SpfBlock *block, unsigned first, unsigned num,
                          const uint8_t *data, bool planar)
{
    const SpfFormat *f = &block->format;
    unsigned size = sample_size(f);

    if (!f->pcm) {
        return;
    }
    for (int c = 0; c < f->channels; c++) {
        const uint8_t *p = data + size * (planar ? c * num : c);

        for (unsigned i = 0; i < num; i++) {
            block->data[c][first + i] = decode_sample(p, f);
            p += size * (planar ? 1 : f->channels);
        }
    }
}

static void write_ep(QcomSpfState *s, SpfModule *m, SpfBlock *block)
{
    uint8_t *data = s->scratch;
    unsigned done = 0;
    SpfBuffer *b;

    start_block(s, block, &m->format);
    while (done < block->frames && (b = first_buffer(s, m))) {
        unsigned size = sample_size(&block->format) * block->format.channels;
        unsigned num;

        if (b->type == SPF_BUFFER_FORMAT) {
            if (done) {
                /* It starts with the next tick */
                break;
            }
            m->format = b->format;
            spf_complete_buffer(s, b, SPF_OK);
            start_block(s, block, &m->format);
            continue;
        }
        if (b->type != SPF_BUFFER_WRITE) {
            spf_complete_buffer(s, b, b->type == SPF_BUFFER_EOS ? SPF_OK
                                                                : SPF_EFAILED);
            continue;
        }
        num = MIN((b->size - b->done) / size, block->frames - done);
        if (num && !spf_read(s, b->handle, b->addr + b->done, data,
                             num * size)) {
            spf_complete_buffer(s, b, SPF_EFAILED);
            continue;
        }
        decode_frames(block, done, num, data, false);
        done += num;
        b->done += num * size;
        if (b->size - b->done < size) {
            spf_complete_buffer(s, b, SPF_OK);
        }
    }
    trace_qcom_spf_write_ep(m->instance, s->tick, done, block->frames);
    if (!done) {
        block->frames = 0;
    }
}

static void read_ep(QcomSpfState *s, SpfModule *m, const SpfBlock *in)
{
    unsigned size = sample_size(&in->format) * in->format.channels;
    uint8_t *data = s->scratch;
    unsigned done = 0;
    SpfBuffer *b;

    for (unsigned i = 0; i < in->frames; i++) {
        for (int c = 0; c < in->format.channels; c++) {
            encode_sample(data + i * size + c * sample_size(&in->format),
                          &in->format, in->data[c][i]);
        }
    }
    while (done < in->frames && (b = first_buffer(s, m))) {
        unsigned num = MIN((b->size - b->done) / size, in->frames - done);

        if (b->type != SPF_BUFFER_READ || !num ||
            !spf_write(s, b->handle, b->addr + b->done, data + done * size,
                       num * size)) {
            spf_complete_buffer(s, b, SPF_EFAILED);
            continue;
        }
        if (!b->done) {
            b->timestamp = s->tick * TICK_US +
                           done * 1000000ULL / in->format.rate;
            b->timestamp_valid = true;
        }
        done += num;
        b->done += num * size;
        if (b->size - b->done < size) {
            spf_complete_buffer(s, b, SPF_OK);
        }
    }
    trace_qcom_spf_read_ep(m->instance, s->tick, done, in->frames);
}

/* A position buffer changes last, so that a client can detect the change */
static void update_ring(QcomSpfState *s, SpfModule *m, uint32_t bytes)
{
    uint32_t old = m->ring_index, new = old + bytes;
    uint32_t position[4];
    uint8_t level[4];

    m->ring_index = new % m->ring_size;
    if (spf_read(s, m->position_handle, m->position, position, 4)) {
        uint32_t counter = le32_to_cpu(position[0]) + 1;
        uint64_t time = (s->tick + 1) * TICK_US;

        position[0] = 0;
        position[1] = cpu_to_le32(m->ring_index);
        position[2] = cpu_to_le32(time);
        position[3] = cpu_to_le32(time >> 32);
        spf_write(s, m->position_handle, m->position, position, 16);
        position[0] = cpu_to_le32(counter);
        spf_write(s, m->position_handle, m->position, position, 4);
    }
    for (unsigned i = 0; i < m->num_watermarks; i++) {
        uint32_t mark = m->watermark[i];

        if ((old < mark && mark <= new) ||
            (old < mark + m->ring_size && mark + m->ring_size <= new)) {
            stl_le_p(level, mark);
            spf_raise_event(s, m, EVENT_WATERMARK, level, sizeof(level));
        }
    }
}

/* Copy the next bytes between the ring buffer and @data */
static void access_ring(QcomSpfState *s, SpfModule *m, uint8_t *data,
                        uint32_t len, bool to_client)
{
    uint32_t first = MIN(len, m->ring_size - m->ring_index);

    if (to_client) {
        spf_write(s, m->ring_handle, m->ring + m->ring_index, data, first);
        spf_write(s, m->ring_handle, m->ring, data + first, len - first);
    } else {
        spf_read(s, m->ring_handle, m->ring + m->ring_index, data, first);
        spf_read(s, m->ring_handle, m->ring, data + first, len - first);
    }
    update_ring(s, m, len);
}

static void pull_ring(QcomSpfState *s, SpfModule *m, SpfBlock *block)
{
    uint8_t *data = s->scratch;
    unsigned len;

    start_block(s, block, &m->format);
    len = block->frames * sample_size(&block->format) * block->format.channels;
    if (len > m->ring_size) {
        block->frames = 0;
        return;
    }
    memset(data, 0, len);
    access_ring(s, m, data, len, false);
    decode_frames(block, 0, block->frames, data, block->format.planar);
}

static void push_ring(QcomSpfState *s, SpfModule *m, const SpfBlock *in)
{
    uint8_t *data = s->scratch;
    unsigned size = sample_size(&in->format), channels = in->format.channels;

    if (in->frames * channels * size > m->ring_size) {
        return;
    }
    for (unsigned i = 0; i < in->frames; i++) {
        for (int c = 0; c < channels; c++) {
            encode_sample(data + (i * channels + c) * size, &in->format,
                          in->data[c][i]);
        }
    }
    access_ring(s, m, data, in->frames * channels * size, true);
}

/* Conversion of channels */

/* If the output doesn't have the channel, use others. The first match wins. */
static const struct {
    uint8_t from, to[2];
    uint16_t gain;
} remap[] = {
    { 1, { 3 }, 11588 },
    { 2, { 3 }, 11588 },
    { 3, { 1, 2 }, 11588 },
    { 4, { 8 }, 16384 }, { 4, { 1 }, 11588 }, { 4, { 3 }, 8192 },
    { 5, { 9 }, 16384 }, { 5, { 2 }, 11588 }, { 5, { 3 }, 8192 },
    { 6, { 1, 2 }, 4096 }, { 6, { 3 }, 4096 },
    { 7, { 8, 9 }, 11588 }, { 7, { 3 }, 8192 }, { 7, { 1, 2 }, 8192 },
    { 8, { 4 }, 16384 }, { 8, { 1 }, 11588 }, { 8, { 3 }, 8192 },
    { 9, { 5 }, 16384 }, { 9, { 2 }, 11588 }, { 9, { 3 }, 8192 },
    { 10, { 8, 9 }, 11588 }, { 10, { 3 }, 8192 }, { 10, { 1, 2 }, 8192 },
    { 11, { 3 }, 16384 }, { 11, { 1, 2 }, 11588 },
    { 12, { 8, 9 }, 11588 }, { 12, { 3 }, 8192 }, { 12, { 1, 2 }, 8192 },
    { 13, { 1, 3 }, 8192 }, { 13, { 1 }, 16384 }, { 13, { 3 }, 11588 },
    { 14, { 2, 3 }, 8192 }, { 14, { 2 }, 16384 }, { 14, { 3 }, 11588 },
    { 15, { 8 }, 16384 }, { 15, { 7 }, 11588 }, { 15, { 1 }, 11588 },
    { 15, { 3 }, 8192 },
    { 16, { 9 }, 16384 }, { 16, { 7 }, 11588 }, { 16, { 2 }, 11588 },
    { 16, { 3 }, 8192 },
};

static int find_channel(const SpfFormat *f, uint8_t type)
{
    for (int i = 0; type && i < f->channels; i++) {
        if (f->map[i] == type) {
            return i;
        }
    }
    return -1;
}

typedef float MixMatrix[SPF_MAX_CHANNELS][SPF_MAX_CHANNELS];

static void default_matrix(MixMatrix gain, const SpfFormat *in,
                           const SpfFormat *out)
{
    float max = 0;

    for (int i = 0; i < in->channels; i++) {
        int o = find_channel(out, in->map[i]);

        if (o >= 0) {
            gain[o][i] = UNITY_Q14;
            continue;
        }
        for (size_t r = 0; r < ARRAY_SIZE(remap); r++) {
            int o0 = find_channel(out, remap[r].to[0]);
            int o1 = find_channel(out, remap[r].to[1]);

            if (remap[r].from == in->map[i] && o0 >= 0 &&
                (o1 >= 0 || !remap[r].to[1])) {
                gain[o0][i] = remap[r].gain;
                if (o1 >= 0) {
                    gain[o1][i] = remap[r].gain;
                }
                break;
            }
        }
    }

    /* The loudest output must not be louder than the input */
    for (int o = 0; o < out->channels; o++) {
        float sum = 0;

        for (int i = 0; i < in->channels; i++) {
            sum += gain[o][i];
        }
        max = MAX(max, sum);
    }
    for (int o = 0; o < out->channels; o++) {
        for (int i = 0; i < in->channels; i++) {
            gain[o][i] = max ? gain[o][i] / max : 1.0f / in->channels;
        }
    }
}

/* Use the table for these channels, if the client set one */
static bool custom_matrix(const SpfModule *m, MixMatrix gain,
                          const SpfFormat *in, const SpfFormat *out)
{
    const uint32_t *config = m->config[CONFIG_MIXER];
    uint32_t len = m->config_len[CONFIG_MIXER] * 2, pos = 2;
    uint32_t num = len ? config[0] : 0;

#define HALFWORD(i) extract32(config[(i) / 2], (i) % 2 * 16, 16)
    while (num-- && pos + 2 <= len) {
        uint32_t outs = HALFWORD(pos), ins = HALFWORD(pos + 1);
        uint32_t maps = pos + 2, gains = maps + outs + ins;
        bool match = outs == out->channels && ins == in->channels;

        pos = ROUND_UP(gains + outs * ins, 2);
        if (pos > len) {
            break;
        }
        for (uint32_t i = 0; match && i < outs + ins; i++) {
            match = HALFWORD(maps + i) ==
                    (i < outs ? out->map[i] : in->map[i - outs]);
        }
        if (match) {
            for (uint32_t i = 0; i < outs * ins; i++) {
                gain[i / ins][i % ins] = (int16_t)HALFWORD(gains + i) /
                                         (float)UNITY_Q14;
            }
            return true;
        }
    }
#undef HALFWORD
    return false;
}

static void mix_channels(const SpfModule *m, SpfBlock *out,
                         const SpfFormat *in_format,
                         float (*in)[SPF_HISTORY + SPF_MAX_FRAMES])
{
    MixMatrix gain = { };

    if (!custom_matrix(m, gain, in_format, &out->format)) {
        default_matrix(gain, in_format, &out->format);
    }
    for (int o = 0; o < out->format.channels; o++) {
        memset(out->data[o], 0, out->frames * sizeof(out->data[o][0]));
        for (int i = 0; i < in_format->channels; i++) {
            if (!gain[o][i]) {
                continue;
            }
            for (unsigned n = 0; n < out->frames; n++) {
                out->data[o][n] += gain[o][i] * in[i][n];
            }
        }
    }
}

/* Conversion of the rate, with a windowed sinc filter */

static void make_filter(void)
{
    for (int i = 0; i < ARRAY_SIZE(filter); i++) {
        double x = M_PI * i / 256, w = x / SPF_FILTER_LOBES;

        filter[i] = i == 0 ? 1 :
                    i >= SPF_FILTER_LOBES * 256 ? 0 :
                    sin(x) / x * (0.42 + 0.5 * cos(w) + 0.08 * cos(2 * w));
    }
}

static float filter_at(double x)
{
    double pos = fabs(x) * 256;
    int i = pos;

    if (i >= SPF_FILTER_LOBES * 256) {
        return 0;
    }
    return filter[i] + (filter[i + 1] - filter[i]) * (pos - i);
}

/*
 * @samples has the history before the block, and gets the result at its start.
 * The output is late by half of the length of the filter.
 */
static void resample(QcomSpfState *s, uint32_t rate_in, uint32_t rate_out,
                     unsigned channels, unsigned frames_out,
                     float (*samples)[SPF_HISTORY + SPF_MAX_FRAMES])
{
    double cutoff = MIN(1.0, (double)rate_out / rate_in);
    int half = MIN(ceil(SPF_FILTER_LOBES / cutoff), SPF_FILTER_HALF);
    uint64_t first_in = samples_at(s->tick, rate_in);
    uint64_t first_out = samples_at(s->tick, rate_out);
    g_autofree float *result = g_new(float, channels * frames_out);

    for (unsigned n = 0; n < frames_out; n++) {
        /* Position relative to the start of the block, in input samples */
        int64_t num = (first_out + n) * rate_in - first_in * rate_out;
        double pos = (double)num / rate_out - (half + 1);
        int first = floor(pos) - half + 1;
        float weight[2 * SPF_FILTER_HALF];

        for (int i = 0; i < 2 * half; i++) {
            weight[i] = cutoff * filter_at((pos - (first + i)) * cutoff);
        }
        for (int c = 0; c < channels; c++) {
            const float *in = samples[c] + SPF_HISTORY + first;
            float sum = 0;

            for (int i = 0; i < 2 * half; i++) {
                sum += weight[i] * in[i];
            }
            result[c * frames_out + n] = sum;
        }
    }
    for (int c = 0; c < channels; c++) {
        memcpy(samples[c], result + c * frames_out,
               frames_out * sizeof(float));
    }
}

static void convert(QcomSpfState *s, SpfModule *m, const SpfBlock *in,
                    SpfBlock *out)
{
    g_autofree float (*samples)[SPF_HISTORY + SPF_MAX_FRAMES] = NULL;
    unsigned channels = in->format.channels;
    const SpfFormat *f = &m->format;

    out->format = in->format;
    out->frames = in->frames;
    if (f->rate) {
        out->format.rate = f->rate;
    }
    if (f->channels) {
        out->format.channels = f->channels;
        memcpy(out->format.map, f->map, sizeof(f->map));
    }
    if (f->bits) {
        out->format.bits = f->bits;
        out->format.q = f->q;
        out->format.planar = f->planar;
    }
    if (!in->frames) {
        return;
    }

    samples = g_malloc(channels * sizeof(samples[0]));
    if (out->format.rate != in->format.rate) {
        if (!m->history) {
            m->history = g_malloc0(SPF_MAX_CHANNELS * sizeof(m->history[0]));
        }
        if (m->history_format.rate != in->format.rate ||
            m->history_format.channels != channels) {
            memset(m->history, 0, SPF_MAX_CHANNELS * sizeof(m->history[0]));
            m->history_format = in->format;
        }
        for (int c = 0; c < channels; c++) {
            memcpy(samples[c], m->history[c], sizeof(m->history[c]));
            memcpy(samples[c] + SPF_HISTORY, in->data[c],
                   in->frames * sizeof(float));
            memcpy(m->history[c], samples[c] + in->frames,
                   sizeof(m->history[c]));
        }
        out->frames = samples_in_tick(s, out->format.rate);
        resample(s, in->format.rate, out->format.rate, channels, out->frames,
                 samples);
    } else {
        for (int c = 0; c < channels; c++) {
            memcpy(samples[c], in->data[c], in->frames * sizeof(float));
        }
    }
    mix_channels(m, out, &in->format, samples);
}

/* Other modules */

static void copy_block(SpfBlock *out, const SpfBlock *in)
{
    out->format = in->format;
    out->frames = in->frames;
    for (int c = 0; c < in->format.channels; c++) {
        memcpy(out->data[c], in->data[c], in->frames * sizeof(float));
    }
}

static const SpfBlock *evaluate(QcomSpfState *s, SpfLink *l);

/* Port 0 stands for the first one which is in use */
static const SpfBlock *input(QcomSpfState *s, SpfModule *m, uint32_t port)
{
    SpfLink *l, *first = NULL;

    QTAILQ_FOREACH(l, &s->links, next) {
        if (l->dst == m->instance &&
            (port ? l->dst_port == port
                  : !first || l->dst_port < first->dst_port)) {
            first = l;
        }
    }
    return first ? evaluate(s, first) : NULL;
}

static void mix(QcomSpfState *s, SpfModule *m, SpfBlock *out)
{
    SpfLink *l;

    out->frames = 0;
    QTAILQ_FOREACH(l, &s->links, next) {
        const SpfBlock *in = l->dst == m->instance ? evaluate(s, l) : NULL;

        if (!in || !in->frames) {
            continue;
        }
        if (!out->frames) {
            copy_block(out, in);
            continue;
        }
        if (in->frames != out->frames) {
            qemu_log_mask(LOG_UNIMP, "spf: mixing of different rates\n");
            continue;
        }
        for (int c = 0; c < MIN(in->format.channels, out->format.channels);
             c++) {
            for (unsigned i = 0; i < in->frames; i++) {
                out->data[c][i] += in->data[c][i];
            }
        }
    }
}

/* Find the format of an output port: port, bits and q, channels, map */
static void route_format(const SpfModule *m, uint32_t port, SpfFormat *f)
{
    const uint32_t *config = m->config[CONFIG_ROUTE_FORMATS];
    uint32_t len = m->config_len[CONFIG_ROUTE_FORMATS], pos = 1;
    uint32_t num = len ? config[0] : 0;

    default_map(f);
    while (num-- && pos + 3 <= len) {
        uint32_t channels = config[pos + 2];

        if (channels > SPF_MAX_CHANNELS ||
            pos + 3 + DIV_ROUND_UP(channels, 2) > len) {
            break;
        }
        if (config[pos] == port) {
            f->bits = extract32(config[pos + 1], 0, 16);
            f->q = extract32(config[pos + 1], 16, 5);
            f->channels = channels;
            for (uint32_t i = 0; i < channels; i++) {
                f->map[i] = extract32(config[pos + 3 + i / 2], i % 2 * 16, 8);
            }
            return;
        }
        pos += 3 + DIV_ROUND_UP(channels, 2);
    }
}

static void route(QcomSpfState *s, SpfModule *m, uint32_t port, SpfBlock *out)
{
    const uint32_t *config = m->config[CONFIG_ROUTES];
    uint32_t len = m->config_len[CONFIG_ROUTES];
    uint32_t num = len ? MIN(config[0], (len - 1) / 4) : 0;

    out->frames = 0;
    out->format = (SpfFormat) { .pcm = true };
    route_format(m, port, &out->format);
    for (uint32_t i = 0; i < num; i++) {
        const uint32_t *r = config + 1 + i * 4;
        const SpfBlock *in = r[2] == port ? input(s, m, r[0]) : NULL;

        if (!in || !in->frames || r[1] >= in->format.channels ||
            r[3] >= out->format.channels) {
            continue;
        }
        if (!out->frames) {
            out->format.rate = in->format.rate;
            complete_format(&out->format);
            out->frames = in->frames;
            for (int c = 0; c < out->format.channels; c++) {
                memset(out->data[c], 0, out->frames * sizeof(float));
            }
        }
        for (unsigned n = 0; n < MIN(in->frames, out->frames); n++) {
            out->data[r[3]][n] += in->data[r[1]][n];
        }
    }
}

static void apply_volume(const SpfModule *m, SpfBlock *out)
{
    for (int c = 0; c < out->format.channels; c++) {
        uint8_t type = out->format.map[c];
        float gain = (float)m->gain / UNITY_Q13;

        if (type < ARRAY_SIZE(m->channel_gain)) {
            gain *= (float)m->channel_gain[type] / UNITY_Q28;
            if (extract32(m->channel_mute, type, 1)) {
                gain = 0;
            }
        }
        if (m->mute) {
            gain = 0;
        }
        for (unsigned i = 0; i < out->frames; i++) {
            out->data[c][i] *= gain;
        }
    }
}

/* The host */

static bool is_companion_interface(const SpfModule *m)
{
    return (m->id == MODULE_TDM_SINK || m->id == MODULE_TDM_SOURCE) &&
           m->interface[0] == TDM_TYPE_RXTX && m->interface[1] == TDM_PRIMARY;
}

static void play(QcomSpfState *s)
{
    s->silence = 0;
    if (!s->playing && !fifo8_is_empty(&s->speaker)) {
        s->playing = true;
        audio_be_set_active_out(s->audio_be, s->voice_out, true);
    }
}

static void speaker_callback(void *opaque, int avail)
{
    QcomSpfState *s = opaque;

    while (s->playing && avail >= SPEAKER_FRAME) {
        uint32_t len = MIN(fifo8_num_used(&s->speaker), avail);
        const uint8_t *data = fifo8_peek_bufptr(&s->speaker, len, &len);
        size_t written = audio_be_write(s->audio_be, s->voice_out,
                                        (void *)data, len);

        if (!written) {
            break;
        }
        fifo8_drop(&s->speaker, written);
        avail -= written;
        if (fifo8_is_empty(&s->speaker)) {
            s->playing = false;
            audio_be_set_active_out(s->audio_be, s->voice_out, false);
        }
    }
}

/* How much sound to keep at most: the host's clock can be slower */
static uint32_t speaker_limit(QcomSpfState *s)
{
    return qemu_clock_virtual_slowdown > 1 ?
           fifo8_num_used(&s->speaker) + fifo8_num_free(&s->speaker) :
           HOST_MAX_LATENCY_FRAMES * SPEAKER_FRAME;
}

/* With how much sound to start */
static uint32_t speaker_start(QcomSpfState *s)
{
    return qemu_clock_virtual_slowdown > 1 ?
           speaker_limit(s) - HOST_MAX_LATENCY_FRAMES * SPEAKER_FRAME :
           HOST_LATENCY_FRAMES * SPEAKER_FRAME;
}

/*
 * If the clock of the guest is slower than real time, the sound comes too
 * slowly. Keep it until it ends or until there is much of it, and play it
 * then, so that it has the right pitch.
 *
 * The companion chip mixes the slots of the interface. Its firmware isn't
 * modeled. Assume that the slots 0, 4, 8, and 12 are for the left side and the
 * slots 2, 6, 10, and 14 for the right one: four streams with two channels
 * each go there. The slots with odd numbers belong to one stream with eight
 * channels; treat them in the same way.
 */
static void play_block(QcomSpfState *s, const SpfBlock *in)
{
    bool silent = true;
    uint8_t data[SPF_MAX_FRAMES * SPEAKER_FRAME];
    unsigned len = in->frames * SPEAKER_FRAME;
    const SpfFormat f = { .bits = 16, .q = 15 };

    if (!s->voice_out) {
        return;
    }
    if (in->frames && in->format.rate != HOST_RATE) {
        qemu_log_mask(LOG_UNIMP, "spf: interface with a rate of %u\n",
                      in->format.rate);
        return;
    }
    for (unsigned i = 0; i < in->frames; i++) {
        float side[2] = { };

        for (int c = 0; c < in->format.channels; c++) {
            side[in->format.channels > 2 ? c / 2 % 2 : c] += in->data[c][i];
        }
        for (int c = 0; c < 2; c++) {
            encode_sample(data + i * SPEAKER_FRAME + c * 2, &f, side[c]);
            silent &= !lduw_le_p(data + i * SPEAKER_FRAME + c * 2);
        }
    }

    if (silent) {
        s->silence += HOST_RATE / SPF_TICKS_PER_SECOND;
        if (s->silence >= END_OF_SOUND_FRAMES) {
            play(s);
        }
        return;
    }
    if (!fifo8_is_empty(&s->speaker)) {
        while (s->silence && fifo8_num_used(&s->speaker) < speaker_limit(s)) {
            fifo8_push_all(&s->speaker, (uint8_t[SPEAKER_FRAME]) { },
                           SPEAKER_FRAME);
            s->silence--;
        }
    }
    s->silence = 0;
    if (fifo8_num_used(&s->speaker) + len <= speaker_limit(s)) {
        fifo8_push_all(&s->speaker, data, len);
    }
    if (fifo8_num_used(&s->speaker) >= speaker_start(s)) {
        play(s);
    }
}

static void microphone_callback(void *opaque, int avail)
{
    QcomSpfState *s = opaque;
    uint8_t data[4096];

    while (avail >= MICROPHONE_FRAME) {
        size_t len = audio_be_read(s->audio_be, s->voice_in, data,
                                   MIN(avail, sizeof(data)));

        if (!len) {
            break;
        }
        avail -= len;
        if (qemu_clock_virtual_slowdown <= 1) {
            /* Don't let the delay grow */
            uint32_t used = fifo8_num_used(&s->microphone);
            uint32_t max = HOST_MAX_LATENCY_FRAMES * MICROPHONE_FRAME;

            if (used + len > max) {
                fifo8_drop(&s->microphone, MIN(used, used + len - max));
            }
        }
        /* Too slow a guest gets the first seconds, with the right pitch */
        fifo8_push_all(&s->microphone, data,
                       MIN(len, fifo8_num_free(&s->microphone)));
    }
}

static void set_recording(QcomSpfState *s, bool recording)
{
    if (s->recording != recording) {
        s->recording = recording;
        fifo8_reset(&s->microphone);
        if (s->voice_in) {
            audio_be_set_active_in(s->audio_be, s->voice_in, recording);
        }
    }
}

/*
 * The slots from the companion chip have different microphones, and the last
 * one has the sound of the loudspeakers, for echo cancellation. The host has
 * one microphone.
 */
static void interface_source(QcomSpfState *s, SpfModule *m, SpfBlock *out)
{
    const SpfFormat f = { .bits = 16, .q = 15 };
    SpfFormat format = m->format;

    default_map(&format);
    start_block(s, out, &format);
    if (!is_companion_interface(m) || out->format.rate != HOST_RATE) {
        return;
    }
    set_recording(s, true);
    s->last_recording = s->tick;
    if (fifo8_num_used(&s->microphone) < out->frames * MICROPHONE_FRAME) {
        return;
    }
    for (unsigned i = 0; i < out->frames; i++) {
        uint8_t sample[MICROPHONE_FRAME];

        fifo8_pop_buf(&s->microphone, sample, sizeof(sample));
        for (int c = 0; c < MIN(out->format.channels, 15); c++) {
            out->data[c][i] = decode_sample(sample, &f);
        }
    }
}

/* Graph */

static const SpfBlock *evaluate(QcomSpfState *s, SpfLink *l)
{
    SpfModule *m = spf_find_module(s, l->src);
    const SpfBlock *in;

    if (l->tick == s->tick) {
        return l->block;
    }
    /* This also stops loops */
    l->tick = s->tick;
    l->block->frames = 0;
    if (!m || !spf_is_started(s, m)) {
        return l->block;
    }

    switch (kind_of(m)) {
    case WRITE_EP:
        write_ep(s, m, l->block);
        return l->block;
    case PULL_RING:
        pull_ring(s, m, l->block);
        return l->block;
    case INTERFACE_SOURCE:
        interface_source(s, m, l->block);
        return l->block;
    case MIX:
        mix(s, m, l->block);
        return l->block;
    case ROUTE:
        route(s, m, l->src_port, l->block);
        return l->block;
    case PAUSE:
        if (m->paused) {
            return l->block;
        }
        break;
    default:
        break;
    }

    in = input(s, m, kind_of(m) == PAIRS ? l->src_port + 1 : 0);
    if (!in) {
        return l->block;
    }
    switch (kind_of(m)) {
    case CONVERT:
        convert(s, m, in, l->block);
        break;
    case VOLUME:
        copy_block(l->block, in);
        apply_volume(m, l->block);
        break;
    case RENDERER:
        copy_block(l->block, in);
        if (in->frames) {
            m->session_us += TICK_US;
            m->session_end_us = (s->tick + 1) * TICK_US;
        }
        break;
    default:
        copy_block(l->block, in);
        break;
    }
    return l->block;
}

static void run_tick(QcomSpfState *s)
{
    SpfModule *m;

    QTAILQ_FOREACH(m, &s->modules, next) {
        const SpfBlock *in;

        if (!is_sink(m) || !spf_is_started(s, m)) {
            continue;
        }
        in = input(s, m, 0);
        if (!in) {
            continue;
        }
        switch (kind_of(m)) {
        case READ_EP:
            if (in->frames) {
                read_ep(s, m, in);
            }
            break;
        case PUSH_RING:
            if (in->frames) {
                push_ring(s, m, in);
            }
            break;
        default:
            if (is_companion_interface(m)) {
                play_block(s, in);
            }
            break;
        }
    }
    if (s->recording && s->tick - s->last_recording > SPF_TICKS_PER_SECOND) {
        set_recording(s, false);
    }
}

static void graph_timer(void *opaque)
{
    QcomSpfState *s = opaque;
    uint64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / TICK_NS;

    if (now - s->tick > MAX_TICKS_BEHIND) {
        s->tick = now - 1;
    }
    while (s->tick < now) {
        s->tick++;
        run_tick(s);
    }
    timer_mod(&s->timer, (s->tick + 1) * TICK_NS);
}

/* The clock of the graph only runs while there is something to do */
void spf_graph_update(QcomSpfState *s)
{
    bool active = false;
    SpfModule *m;

    QTAILQ_FOREACH(m, &s->modules, next) {
        active |= is_sink(m) && spf_is_started(s, m);
    }
    if (active && !timer_pending(&s->timer)) {
        s->tick = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / TICK_NS;
        timer_mod(&s->timer, (s->tick + 1) * TICK_NS);
    } else if (!active && timer_pending(&s->timer)) {
        timer_del(&s->timer);
        play(s);
        set_recording(s, false);
    }
}

void spf_init_module(SpfModule *m)
{
    m->gain = UNITY_Q13;
    for (int i = 0; i < ARRAY_SIZE(m->channel_gain); i++) {
        m->channel_gain[i] = UNITY_Q28;
    }
}

/* Parameters */

static bool set_format(SpfFormat *f, uint32_t rate, uint32_t bits, uint32_t q,
                       uint32_t channels)
{
    if (rate > SPF_MAX_RATE || channels > SPF_MAX_CHANNELS ||
        (bits != 0 && bits != 16 && bits != 24 && bits != 32) ||
        q >= MAX(bits, 1)) {
        return false;
    }
    *f = (SpfFormat) {
        .pcm = true,
        .rate = rate,
        .bits = bits,
        .q = q,
        .channels = channels,
    };
    default_map(f);
    return true;
}

static void copy_map(SpfFormat *f, const uint8_t *map, uint32_t len,
                     unsigned size)
{
    for (uint32_t i = 0; i < MIN(f->channels, len / size); i++) {
        f->map[i] = map[i * size];
    }
}

/* Negative numbers mean the same as in the input */
static uint32_t or_native(int32_t value)
{
    return MAX(value, 0);
}

bool spf_parse_media_format(SpfFormat *f, const uint8_t *data, uint32_t len)
{
    if (len < 12) {
        return false;
    }
    if (ldl_le_p(data) != DATA_FORMAT_FIXED_POINT ||
        ldl_le_p(data + 4) != MEDIA_FORMAT_PCM) {
        qemu_log_mask(LOG_UNIMP, "spf: media format 0x%x\n",
                      ldl_le_p(data + 4));
        *f = (SpfFormat) { .pcm = false };
        return true;
    }
    if (len < 28 ||
        !set_format(f, ldl_le_p(data + 12), lduw_le_p(data + 20),
                    lduw_le_p(data + 22), lduw_le_p(data + 26))) {
        return false;
    }
    f->planar = data[19] > PCM_INTERLEAVED;
    copy_map(f, data + 28, len - 28, 1);
    return true;
}

static bool parse_output_format(SpfFormat *f, const uint8_t *data,
                                uint32_t len)
{
    if (len < 28 || ldl_le_p(data + 4) != MEDIA_FORMAT_PCM) {
        return false;
    }
    if (!set_format(f, 0, or_native((int16_t)lduw_le_p(data + 16)),
                    or_native((int16_t)lduw_le_p(data + 18)),
                    or_native((int16_t)lduw_le_p(data + 26)))) {
        return false;
    }
    copy_map(f, data + 28, len - 28, 1);
    return true;
}

static void set_config(SpfModule *m, int index, const uint8_t *data,
                       uint32_t len)
{
    m->config_len[index] = len / 4;
    for (uint32_t i = 0; i < len / 4; i++) {
        m->config[index][i] = ldl_le_p(data + i * 4);
    }
}

static uint32_t set_channel_volume(SpfModule *m, uint32_t id,
                                   const uint8_t *data, uint32_t len)
{
    uint32_t num = ldl_le_p(data);

    if (num > (len - 4) / 12) {
        return SPF_EBADPARAM;
    }
    for (uint32_t i = 0; i < num; i++) {
        uint32_t mask = ldl_le_p(data + 4 + i * 12);
        uint32_t value = ldl_le_p(data + 12 + i * 12);

        for (int c = 0; c < 32; c++) {
            if (!extract32(mask, c, 1)) {
                continue;
            }
            if (id == PARAM_CHANNEL_GAIN) {
                m->channel_gain[c] = value;
            } else {
                m->channel_mute = deposit32(m->channel_mute, c, 1, !!value);
            }
        }
    }
    return SPF_OK;
}

uint32_t spf_set_param(QcomSpfState *s, SpfModule *m, uint32_t id,
                       const uint8_t *data, uint32_t len)
{
    SpfFormat f;

    switch (id) {
    case PARAM_MEDIA_FORMAT:
        return spf_parse_media_format(&m->format, data, len) ? SPF_OK
                                                             : SPF_EBADPARAM;
    case PARAM_PCM_OUTPUT_FORMAT:
        return parse_output_format(&m->format, data, len) ? SPF_OK
                                                          : SPF_EBADPARAM;
    case PARAM_CONVERTER_FORMAT:
        if (len < 8 ||
            !set_format(&f, or_native(ldl_le_p(data)), 0, 0,
                        or_native((int16_t)lduw_le_p(data + 6)))) {
            return SPF_EBADPARAM;
        }
        /* Widths only matter for memory. A later module sets that. */
        copy_map(&f, data + 8, len - 8, 2);
        m->format = f;
        return SPF_OK;
    case PARAM_EP_FORMAT:
        if (len < 12 ||
            !set_format(&m->format, ldl_le_p(data), lduw_le_p(data + 4),
                        0, lduw_le_p(data + 6))) {
            return SPF_EBADPARAM;
        }
        return SPF_OK;
    case PARAM_TDM_INTERFACE:
        if (len < 8) {
            return SPF_EBADPARAM;
        }
        m->interface[0] = ldl_le_p(data);
        m->interface[1] = ldl_le_p(data + 4);
        return SPF_OK;
    case PARAM_CHANNEL_MIXER:
    case PARAM_ROUTES:
    case PARAM_ROUTE_FORMATS:
        if (len > sizeof(m->config[0])) {
            return SPF_ENORESOURCE;
        }
        set_config(m, id == PARAM_CHANNEL_MIXER ? CONFIG_MIXER :
                   id == PARAM_ROUTES ? CONFIG_ROUTES : CONFIG_ROUTE_FORMATS,
                   data, len);
        return SPF_OK;
    case PARAM_GAIN:
    case PARAM_MASTER_GAIN:
        if (len < 2) {
            return SPF_EBADPARAM;
        }
        m->gain = lduw_le_p(data);
        return SPF_OK;
    case PARAM_MASTER_MUTE:
        if (len < 4) {
            return SPF_EBADPARAM;
        }
        m->mute = ldl_le_p(data);
        return SPF_OK;
    case PARAM_CHANNEL_GAIN:
    case PARAM_CHANNEL_MUTE:
        return len < 4 ? SPF_EBADPARAM : set_channel_volume(m, id, data, len);
    case PARAM_PAUSE:
    case PARAM_RESUME:
        m->paused = id == PARAM_PAUSE;
        spf_raise_event(s, m, m->paused ? EVENT_PAUSED : EVENT_RESUMED, NULL,
                        0);
        return SPF_OK;
    case PARAM_RING:
        if (len < 28) {
            return SPF_EBADPARAM;
        }
        m->ring = ldq_le_p(data);
        m->ring_size = ldl_le_p(data + 8);
        m->ring_handle = ldl_le_p(data + 12);
        m->position = ldq_le_p(data + 16);
        m->position_handle = ldl_le_p(data + 24);
        m->ring_index = 0;
        return m->ring_size > INT32_MAX ? SPF_EBADPARAM : SPF_OK;
    default:
        /* Calibration of modules which aren't modeled */
        return SPF_OK;
    }
}

uint32_t spf_get_param(QcomSpfState *s, SpfModule *m, uint32_t id,
                       uint8_t *data, uint32_t size)
{
    switch (id) {
    case PARAM_SESSION_TIME:
        if (size < 28) {
            return 0;
        }
        stq_le_p(data, m->session_us);
        stq_le_p(data + 8, m->session_end_us);
        stq_le_p(data + 16, m->session_us);
        stl_le_p(data + 24, m->session_us ? 0x80000000 : 0);
        return 28;
    default:
        return 0;
    }
}

uint32_t spf_event_config(SpfModule *m, uint32_t id, const uint8_t *data,
                          uint32_t len)
{
    uint32_t num;

    if (id != EVENT_WATERMARK) {
        return SPF_OK;
    }
    num = len >= 4 ? ldl_le_p(data) : 0;
    if (num > SPF_NUM_WATERMARKS || len < 4 + num * 4) {
        return SPF_EBADPARAM;
    }
    m->num_watermarks = num;
    for (uint32_t i = 0; i < num; i++) {
        m->watermark[i] = ldl_le_p(data + 4 + i * 4);
    }
    return SPF_OK;
}

void spf_graph_init(QcomSpfState *s)
{
    const struct audsettings speaker = {
        .freq = HOST_RATE, .nchannels = 2, .fmt = AUDIO_FORMAT_S16,
    };
    const struct audsettings microphone = {
        .freq = HOST_RATE, .nchannels = 1, .fmt = AUDIO_FORMAT_S16,
    };

    make_filter();
    s->scratch = g_malloc(SCRATCH_SIZE);
    timer_init_ns(&s->timer, QEMU_CLOCK_VIRTUAL, graph_timer, s);
    fifo8_create(&s->speaker, HOST_FIFO_SECONDS * HOST_RATE * SPEAKER_FRAME);
    fifo8_create(&s->microphone,
                 HOST_FIFO_SECONDS * HOST_RATE * MICROPHONE_FRAME);
    s->voice_out = audio_be_open_out(s->audio_be, NULL, "speaker", s,
                                     speaker_callback, &speaker);
    s->voice_in = audio_be_open_in(s->audio_be, NULL, "microphone", s,
                                   microphone_callback, &microphone);
}

void spf_graph_finalize(QcomSpfState *s)
{
    timer_del(&s->timer);
    audio_be_close_out(s->audio_be, s->voice_out);
    audio_be_close_in(s->audio_be, s->voice_in);
    fifo8_destroy(&s->speaker);
    fifo8_destroy(&s->microphone);
    g_free(s->scratch);
}
