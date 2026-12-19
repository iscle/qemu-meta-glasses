/*
 * Qualcomm Adreno 600 series GPU: formats, memory accesses, and textures
 *
 * The descriptors and formats are documented in Mesa
 * (src/freedreno/registers/adreno, src/freedreno/fdl).
 *
 * Simplifications: anisotropic and cubic filters are linear ones, and formats
 * with compressed blocks or more than one plane read as opaque black.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "system/dma.h"
#include "qcom_adreno_3d.h"
#include "trace.h"

#include <math.h>

#define FORMAT(_type, _cpp, ...) \
    { .type = TYPE_ ## _type, .cpp = _cpp, .width = { __VA_ARGS__ } }

/* Consecutive numbers */
#define FORMATS_NORM(n, ...) \
    [n] = FORMAT(UNORM, __VA_ARGS__), \
    [n + 1] = FORMAT(SNORM, __VA_ARGS__)
#define FORMATS_INT(n, ...) \
    [n] = FORMAT(UINT, __VA_ARGS__), \
    [n + 1] = FORMAT(SINT, __VA_ARGS__)

const AdrenoFormat qcom_adreno_formats[256] = {
    [FMT6_A8_UNORM]         = FORMAT(UNORM, 1, 0, 0, 0, 8),
    FORMATS_NORM(0x03, 1, 8),
    FORMATS_INT(0x05, 1, 8),
    [FMT6_4_4_4_4_UNORM]    = FORMAT(UNORM, 2, 4, 4, 4, 4),
    [FMT6_5_5_5_1_UNORM]    = FORMAT(UNORM, 2, 5, 5, 5, 1),
    [FMT6_1_5_5_5_UNORM]    = FORMAT(UNORM, 2, 5, 5, 5, 1),
    [FMT6_5_6_5_UNORM]      = FORMAT(UNORM, 2, 5, 6, 5),
    FORMATS_NORM(0x0f, 2, 8, 8),
    FORMATS_INT(0x11, 2, 8, 8),
    [FMT6_L8_A8_UNORM]      = FORMAT(UNORM, 2, 8, 8),
    FORMATS_NORM(0x15, 2, 16),
    [0x17]                  = FORMAT(FLOAT, 2, 16),
    FORMATS_INT(0x18, 2, 16),
    FORMATS_NORM(0x21, 3, 8, 8, 8),
    FORMATS_INT(0x23, 3, 8, 8, 8),
    [FMT6_8_8_8_8_UNORM]    = FORMAT(UNORM, 4, 8, 8, 8, 8),
    [FMT6_8_8_8_X8_UNORM]   = FORMAT(UNORM, 4, 8, 8, 8, 8),
    [0x32]                  = FORMAT(SNORM, 4, 8, 8, 8, 8),
    FORMATS_INT(0x33, 4, 8, 8, 8, 8),
    [FMT6_9_9_9_E5_FLOAT]   = FORMAT(FLOAT_9_9_9_E5, 4, 9, 9, 9),
    [FMT6_10_10_10_2_UNORM] = FORMAT(UNORM, 4, 10, 10, 10, 2),
    [FMT6_10_10_10_2_UNORM_DEST] = FORMAT(UNORM, 4, 10, 10, 10, 2),
    [0x39]                  = FORMAT(SNORM, 4, 10, 10, 10, 2),
    FORMATS_INT(0x3a, 4, 10, 10, 10, 2),
    [FMT6_11_11_10_FLOAT]   = FORMAT(FLOAT_11_11_10, 4, 11, 11, 10),
    FORMATS_NORM(0x43, 4, 16, 16),
    [0x45]                  = FORMAT(FLOAT, 4, 16, 16),
    FORMATS_INT(0x46, 4, 16, 16),
    FORMATS_NORM(0x48, 4, 32),
    [FMT6_32_FLOAT]         = FORMAT(FLOAT, 4, 32),
    FORMATS_INT(0x4b, 4, 32),
    [0x4d]                  = FORMAT(FIXED, 4, 32),
    FORMATS_NORM(0x58, 6, 16, 16, 16),
    [0x5a]                  = FORMAT(FLOAT, 6, 16, 16, 16),
    FORMATS_INT(0x5b, 6, 16, 16, 16),
    FORMATS_NORM(0x60, 8, 16, 16, 16, 16),
    [0x62]                  = FORMAT(FLOAT, 8, 16, 16, 16, 16),
    FORMATS_INT(0x63, 8, 16, 16, 16, 16),
    FORMATS_NORM(0x65, 8, 32, 32),
    [0x67]                  = FORMAT(FLOAT, 8, 32, 32),
    FORMATS_INT(0x68, 8, 32, 32),
    [0x6a]                  = FORMAT(FIXED, 8, 32, 32),
    FORMATS_NORM(0x70, 12, 32, 32, 32),
    FORMATS_INT(0x72, 12, 32, 32, 32),
    [0x74]                  = FORMAT(FLOAT, 12, 32, 32, 32),
    [0x75]                  = FORMAT(FIXED, 12, 32, 32, 32),
    FORMATS_NORM(0x80, 16, 32, 32, 32, 32),
    [0x82]                  = FORMAT(FLOAT, 16, 32, 32, 32, 32),
    FORMATS_INT(0x83, 16, 32, 32, 32, 32),
    [0x85]                  = FORMAT(FIXED, 16, 32, 32, 32, 32),
    [FMT6_Z24_UNORM_S8_UINT_AS_R8G8B8A8] = FORMAT(UNORM, 4, 8, 8, 8, 8),
    [FMT6_Z24_UNORM_S8_UINT] = FORMAT(DEPTH_STENCIL, 4, 24, 8),
    [FMT6_Z24_UINT_S8_UINT] = FORMAT(UINT, 4, 24, 8),
};

/* Components from the lowest bits to the highest ones */
static const uint8_t swap_order[4][4] = {
    [SWAP_WZYX] = { 0, 1, 2, 3 },
    [SWAP_WXYZ] = { 2, 1, 0, 3 },
    [SWAP_ZYXW] = { 3, 0, 1, 2 },
    [SWAP_XYZW] = { 3, 2, 1, 0 },
};

float qcom_adreno_half_to_float(uint16_t half)
{
    AdrenoValue v;
    int exp = extract32(half, 10, 5);

    if (exp == 0) {
        v.f = (half & 0x3ff) * 0x1p-24f;
        v.u |= (uint32_t)(half & 0x8000) << 16;
    } else {
        v.u = (uint32_t)(half & 0x8000) << 16 | (half & 0x3ff) << 13 |
              (exp == 31 ? 255 : exp + 112) << 23;
    }
    return v.f;
}

static uint16_t float_to_half(float value)
{
    AdrenoValue v = { .f = fabsf(value) };
    uint16_t sign = signbit(value) ? 0x8000 : 0;

    if (isnan(value)) {
        return sign | 0x7e00;
    }
    if (v.f >= 65520.0f) {
        return sign | 0x7c00;
    }
    if (v.f < 0x1p-14f) {
        return sign | (uint16_t)lrintf(v.f * 0x1p24f);
    }
    v.u += (15 - 127) * (1 << 23) + 0xfff + (v.u >> 13 & 1);
    return sign | v.u >> 13;
}

/* Floating point numbers with 5 bits of exponent and no sign */
static float unpack_small_float(uint32_t value, unsigned mantissa)
{
    return qcom_adreno_half_to_float(value << (10 - mantissa));
}

static uint32_t pack_small_float(float value, unsigned mantissa)
{
    if (!(value > 0)) {
        return isnan(value) ? MAKE_64BIT_MASK(mantissa - 1, 6) : 0;
    }
    /* Rounds towards zero */
    return float_to_half(value) >> (10 - mantissa);
}

static float srgb_to_linear(float c)
{
    return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f);
}

static float linear_to_srgb(float c)
{
    if (!(c > 0)) {
        return 0;
    }
    return c < 0.0031308f ? c * 12.92f :
           c < 1 ? 1.055f * powf(c, 1 / 2.4f) - 0.055f : 1;
}

static void unpack_component(const AdrenoFormat *f, uint32_t raw,
                             unsigned width, AdrenoValue *v)
{
    uint32_t max = MAKE_64BIT_MASK(0, width);

    switch (f->type) {
    case TYPE_UNORM:
        v->f = width == 32 ? raw * (1 / 4294967295.0) : (float)raw / max;
        break;
    case TYPE_SNORM:
        v->f = MAX(sextract32(raw, 0, width) / (double)(max >> 1), -1.0);
        break;
    case TYPE_SINT:
        v->i = sextract32(raw, 0, width);
        break;
    case TYPE_FLOAT:
        if (width == 16) {
            v->f = qcom_adreno_half_to_float(raw);
        } else {
            v->u = raw;
        }
        break;
    case TYPE_FIXED:
        v->f = (int32_t)raw / 65536.0f;
        break;
    default:
        v->u = raw;
        break;
    }
}

static uint32_t pack_component(const AdrenoFormat *f, AdrenoValue v,
                               unsigned width)
{
    uint32_t max = MAKE_64BIT_MASK(0, width);

    switch (f->type) {
    case TYPE_UNORM:
        return !(v.f > 0) ? 0 : v.f >= 1 ? max : lrint((double)v.f * max);
    case TYPE_SNORM:
        return isnan(v.f) ? 0 :
               (uint32_t)llrint(MIN(MAX(v.f, -1.0), 1.0) * (max >> 1)) & max;
    case TYPE_SINT:
        max >>= 1;
        return MIN(MAX(v.i, -(int64_t)max - 1), (int64_t)max) &
               MAKE_64BIT_MASK(0, width);
    case TYPE_UINT:
        return MIN(v.u, max);
    case TYPE_FLOAT:
        return width == 16 ? float_to_half(v.f) : v.u;
    case TYPE_FIXED:
        return lrintf(v.f * 65536.0f);
    default:
        return v.u & max;
    }
}

void qcom_adreno_unpack(unsigned format, unsigned swap, bool srgb,
                        const uint8_t *p, AdrenoValue value[4])
{
    const AdrenoFormat *f = &qcom_adreno_formats[format];
    const uint8_t *order = swap_order[swap & 3];
    uint32_t raw;

    for (int i = 0; i < 3; i++) {
        value[i].u = 0;
    }
    if (adreno_format_is_int(format)) {
        value[3].u = 1;
    } else {
        value[3].f = 1;
    }
    switch (f->type) {
    case TYPE_NONE:
        return;
    case TYPE_DEPTH_STENCIL:
        raw = ldl_le_p(p);
        value[0].f = (raw & 0xffffff) / 16777215.0f;
        value[1].u = raw >> 24;
        return;
    case TYPE_FLOAT_11_11_10:
        raw = ldl_le_p(p);
        value[0].f = unpack_small_float(raw & 0x7ff, 6);
        value[1].f = unpack_small_float(raw >> 11 & 0x7ff, 6);
        value[2].f = unpack_small_float(raw >> 22, 5);
        return;
    case TYPE_FLOAT_9_9_9_E5:
        raw = ldl_le_p(p);
        for (int i = 0; i < 3; i++) {
            value[i].f = ldexpf(raw >> (9 * i) & 0x1ff, (int)(raw >> 27) - 24);
        }
        return;
    }
    if (f->cpp == 1 || f->cpp == 2 || f->cpp == 4) {
        raw = f->cpp == 1 ? *p : f->cpp == 2 ? lduw_le_p(p) : ldl_le_p(p);
        for (int i = 0; i < 4; i++) {
            unsigned c = order[i], width = f->width[c];

            if (width) {
                unpack_component(f, width == 32 ? raw :
                                 raw & ((1u << width) - 1), width, &value[c]);
                raw = width == 32 ? 0 : raw >> width;
            }
        }
    } else {
        for (int i = 0; i < 4 && f->width[i]; i++) {
            unsigned width = f->width[i];

            raw = width == 8 ? p[i] : width == 16 ? lduw_le_p(p + i * 2) :
                  ldl_le_p(p + i * 4);
            unpack_component(f, raw, width, &value[i]);
        }
    }
    if (srgb) {
        for (int i = 0; i < 3; i++) {
            value[i].f = srgb_to_linear(value[i].f);
        }
    }
}

void qcom_adreno_pack(unsigned format, unsigned swap, bool srgb,
                      const AdrenoValue value[4], uint8_t *p)
{
    const AdrenoFormat *f = &qcom_adreno_formats[format];
    const uint8_t *order = swap_order[swap & 3];
    AdrenoValue v[4];
    uint32_t raw = 0;

    memcpy(v, value, sizeof(v));
    if (srgb) {
        for (int i = 0; i < 3; i++) {
            v[i].f = linear_to_srgb(v[i].f);
        }
    }
    switch (f->type) {
    case TYPE_NONE:
        return;
    case TYPE_DEPTH_STENCIL:
        raw = !(v[0].f > 0) ? 0 :
              v[0].f >= 1 ? 0xffffff : lrint(v[0].f * 16777215.0);
        stl_le_p(p, raw | v[1].u << 24);
        return;
    case TYPE_FLOAT_11_11_10:
        stl_le_p(p, pack_small_float(v[0].f, 6) |
                    pack_small_float(v[1].f, 6) << 11 |
                    pack_small_float(v[2].f, 5) << 22);
        return;
    case TYPE_FLOAT_9_9_9_E5:
        /* Can not be rendered to */
        return;
    }
    if (f->cpp == 1 || f->cpp == 2 || f->cpp == 4) {
        unsigned shift = 0;

        for (int i = 0; i < 4; i++) {
            unsigned c = order[i];

            if (f->width[c]) {
                raw |= pack_component(f, v[c], f->width[c]) << shift;
                shift += f->width[c];
            }
        }
        if (f->cpp == 1) {
            *p = raw;
        } else if (f->cpp == 2) {
            stw_le_p(p, raw);
        } else {
            stl_le_p(p, raw);
        }
        return;
    }
    for (int i = 0; i < 4 && f->width[i]; i++) {
        raw = pack_component(f, v[i], f->width[i]);
        if (f->width[i] == 8) {
            p[i] = raw;
        } else if (f->width[i] == 16) {
            stw_le_p(p + i * 2, raw);
        } else {
            stl_le_p(p + i * 4, raw);
        }
    }
}

static void unmap_page(QcomAdreno3d *g, AdrenoPage *page)
{
    if (page->mapped) {
        dma_memory_unmap(&g->gpu->gpu_as, page->mapped, ADRENO_PAGE_SIZE,
                         page->write ? DMA_DIRECTION_FROM_DEVICE :
                                       DMA_DIRECTION_TO_DEVICE,
                         ADRENO_PAGE_SIZE);
        page->mapped = NULL;
    }
    page->va = UINT64_MAX;
}

uint8_t *qcom_adreno_map_page(QcomAdreno3d *g, uint64_t va, bool write)
{
    AdrenoPage *page = &g->pages[(va >> ADRENO_PAGE_BITS) % ADRENO_NUM_PAGES];
    uint64_t start = va & ~(uint64_t)(ADRENO_PAGE_SIZE - 1);
    dma_addr_t size = ADRENO_PAGE_SIZE;
    void *ptr;

    unmap_page(g, page);
    g->mapped = true;
    ptr = dma_memory_map(&g->gpu->gpu_as, start & ADRENO_VA_MASK, &size,
                         write ? DMA_DIRECTION_FROM_DEVICE :
                                 DMA_DIRECTION_TO_DEVICE,
                         MEMTXATTRS_UNSPECIFIED);
    if (ptr && size < ADRENO_PAGE_SIZE) {
        dma_memory_unmap(&g->gpu->gpu_as, ptr, size,
                         write ? DMA_DIRECTION_FROM_DEVICE :
                                 DMA_DIRECTION_TO_DEVICE, 0);
        ptr = NULL;
    }
    if (!ptr) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: no memory to %s at 0x%"
                      PRIx64 "\n", write ? "write" : "read", va);
        memset(g->no_page, 0, ADRENO_PAGE_SIZE);
    }
    page->va = start;
    page->write = write;
    page->mapped = ptr;
    page->ptr = ptr ?: g->no_page;
    return page->ptr + (va & (ADRENO_PAGE_SIZE - 1));
}

/* Before others may use the memory or change the page tables */
void qcom_adreno_unmap_all(QcomAdreno3d *g)
{
    if (!g->mapped) {
        return;
    }
    for (int i = 0; i < ADRENO_NUM_PAGES; i++) {
        unmap_page(g, &g->pages[i]);
    }
    g->mapped = false;
}

void qcom_adreno_read(QcomAdreno3d *g, uint64_t va, void *buf, size_t size)
{
    uint8_t *p = buf;

    while (size) {
        size_t n = MIN(size, ADRENO_PAGE_SIZE - (va & (ADRENO_PAGE_SIZE - 1)));

        memcpy(p, adreno_ptr(g, va, false), n);
        va += n;
        p += n;
        size -= n;
    }
}

/* See a6xx_set_ubwc_config() in Linux */
static void get_tile_config(QcomAdreno3d *g, QcomTileConfig *config)
{
    uint32_t mode = g->gpu->regs[REG_RB_NC_MODE_CNTL];

    config->highest_bank_bit = 13 + extract32(mode, 1, 2) +
                               (extract32(mode, 10, 1) << 2);
    config->swizzle_levels = 4 | (extract32(mode, 12, 1) ? 0 : 2);
    /*
     * Always so with UBWC 3.1. There is a bit for it (RBBM_NC_MODE_CNTL), but
     * the driver for this GPU does not set it, and uploads images like this.
     */
    config->macrotile_8ch = true;
}

void qcom_adreno_surface_init(QcomAdreno3d *g, AdrenoSurface *surface,
                              uint64_t base, uint32_t pitch, unsigned mode,
                              unsigned format, unsigned samples)
{
    const AdrenoFormat *f = &qcom_adreno_formats[format];

    surface->base = base;
    surface->pitch = pitch;
    surface->mode = mode;
    surface->cpp = MAX(f->cpp, 1);
    surface->samples = samples;
    if (mode == TILE6_3) {
        QcomTileConfig config;

        get_tile_config(g, &config);
        qcom_tile_init(&surface->tile, &config, surface->cpp * samples,
                       f->cpp == 2 && f->width[1] == 8 && samples == 1, pitch);
    }
}

/* Textures */

enum {
    TEX_1D,
    TEX_2D,
    TEX_CUBE,
    TEX_3D,
    TEX_BUFFER,
};

enum {
    FILTER_NEAREST,
    FILTER_LINEAR,
    FILTER_ANISO,
    FILTER_CUBIC,
};

enum {
    WRAP_REPEAT,
    WRAP_CLAMP_TO_EDGE,
    WRAP_MIRROR_REPEAT,
    WRAP_CLAMP_TO_BORDER,
    WRAP_MIRROR_CLAMP,
};

#define MAX_LEVELS              16

typedef struct TexLevel {
    AdrenoSurface surface;
    uint32_t layer_size;
    uint32_t width;
    uint32_t height;
    uint32_t depth;
} TexLevel;

typedef struct Texture {
    const uint32_t *descriptor;
    uint8_t format;
    uint8_t swap;
    uint8_t type;
    uint8_t levels;
    uint8_t samples;
    uint8_t swizzle[4];
    bool srgb;
    bool rgba8;                 /* without a conversion */
    bool is_int;
    uint32_t layers;
    uint32_t loaded;            /* mask of levels */
    uint64_t base;
    TexLevel level[MAX_LEVELS];
} Texture;

typedef struct Sampler {
    const uint32_t *descriptor;
    uint8_t mag;
    uint8_t min;
    uint8_t wrap[3];
    uint8_t compare;
    uint8_t reduction;
    bool mip_linear;
    bool unnormalized;
    float bias;
    float min_lod;
    float max_lod;
    AdrenoValue border[4];
} Sampler;

static uint32_t minify(uint32_t size, unsigned level)
{
    return MAX(size >> level, 1);
}

static void init_texture(QcomAdreno3d *g, Texture *t, const uint32_t *d)
{
    const AdrenoFormat *f;

    t->descriptor = d;
    t->format = extract32(d[0], 22, 8);
    t->swap = extract32(d[0], 30, 2);
    t->srgb = extract32(d[0], 2, 1);
    t->samples = 1 << extract32(d[0], 20, 2);
    for (int i = 0; i < 4; i++) {
        t->swizzle[i] = extract32(d[0], 4 + i * 3, 3);
    }
    t->type = extract32(d[2], 29, 3);
    t->levels = t->type == TEX_BUFFER ? 1 :
                MIN(extract32(d[0], 16, 4) + 1, MAX_LEVELS);
    t->layers = MAX(extract32(d[5], 17, 13), 1);
    t->base = (d[4] & ~0x3fU) | (uint64_t)extract32(d[5], 0, 17) << 32;
    t->is_int = adreno_format_is_int(t->format);
    t->rgba8 = (t->format == FMT6_8_8_8_8_UNORM && t->swap == SWAP_WZYX &&
                !t->srgb);
    t->loaded = 0;

    f = &qcom_adreno_formats[t->format];
    if (!f->type && !test_and_set_bit(t->format, (unsigned long *)g->logged)) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: texture with format 0x%02x\n",
                      t->format);
    }
}

/* The layout is the one of fdl6_layout_image() in Mesa */
static const TexLevel *get_level(QcomAdreno3d *g, Texture *t, unsigned n)
{
    const uint32_t *d = t->descriptor;
    const AdrenoFormat *f = &qcom_adreno_formats[t->format];
    unsigned mode = extract32(d[0], 0, 2);
    unsigned cpp = MAX(f->cpp, 1) * t->samples;
    uint32_t width = extract32(d[1], 0, 15), height = extract32(d[1], 15, 15);
    uint32_t pitch0 = extract32(d[2], 7, 22);
    uint32_t align = 64U << extract32(d[2], 0, 4);
    uint32_t array_pitch = extract32(d[3], 0, 23) << 12;
    uint32_t min_size = extract32(d[3], 23, 4) << 12;
    bool tile_all = extract32(d[3], 27, 1);
    uint64_t offset = 0;
    uint32_t layer_size = array_pitch;

    if (t->loaded & BIT(n)) {
        return &t->level[n];
    }
    if (t->type == TEX_BUFFER) {
        /* The size has more bits than the fields for images */
        width |= height << 15;
        height = 1;
        mode = TILE6_LINEAR;
    }
    for (unsigned i = 0; i <= n; i++) {
        TexLevel *level = &t->level[i];
        uint32_t pitch = ROUND_UP(minify(pitch0, i), align);
        uint32_t rows = minify(height, i);
        unsigned level_mode = mode;

        if (mode == TILE6_3 && !tile_all && i && minify(width, i) < 16) {
            level_mode = TILE6_LINEAR;
        }
        if (level_mode) {
            bool tall = cpp == 1 || (f->cpp == 2 && f->width[1] == 8 &&
                                     t->samples == 1);

            rows = ROUND_UP(rows, tall ? 32 : 16);
        }
        if (t->type == TEX_3D && i) {
            /* Halves in both directions until it would be too small */
            layer_size = MAX(array_pitch >> (i * 2), min_size);
            layer_size = ROUND_UP(MAX(layer_size, rows * pitch), 4096);
        }
        if (i == n) {
            qcom_adreno_surface_init(g, &level->surface, t->base + offset,
                                     pitch, level_mode, t->format, t->samples);
            level->width = minify(MAX(width, 1), i);
            level->height = minify(MAX(height, 1), i);
            level->depth = t->type == TEX_3D ? minify(t->layers, i) :
                           t->layers;
            level->layer_size = layer_size;
        }
        if (t->type == TEX_3D) {
            offset += (uint64_t)layer_size * minify(t->layers, i);
        } else {
            offset += rows * pitch;
        }
    }
    t->loaded |= BIT(n);
    return &t->level[n];
}

static void init_sampler(QcomAdreno3d *g, Sampler *s, const uint32_t *d)
{
    uint64_t border = deposit64(g->gpu->regs[REG_TPL1_GFX_BORDER_COLOR_BASE],
                                32, 32,
                                g->gpu->regs[REG_TPL1_GFX_BORDER_COLOR_BASE +
                                             1]);

    s->descriptor = d;
    s->mip_linear = extract32(d[0], 0, 1) || extract32(d[1], 6, 1);
    s->mag = extract32(d[0], 1, 2);
    s->min = extract32(d[0], 3, 2);
    for (int i = 0; i < 3; i++) {
        s->wrap[i] = extract32(d[0], 5 + i * 3, 3);
    }
    s->bias = sextract32(d[0], 19, 13) / 256.0f;
    s->compare = extract32(d[1], 1, 3);
    s->unnormalized = extract32(d[1], 5, 1);
    s->max_lod = extract32(d[1], 8, 12) / 256.0f;
    s->min_lod = extract32(d[1], 20, 12) / 256.0f;
    s->reduction = extract32(d[2], 0, 2);
    if (extract32(d[2], 4, 1)) {
        static const float fast[4][4] = {
            { 0, 0, 0, 0 }, { 0, 0, 0, 1 }, { 1, 1, 1, 0 }, { 1, 1, 1, 1 },
        };

        for (int i = 0; i < 4; i++) {
            s->border[i].f = fast[extract32(d[2], 2, 2)][i];
        }
    } else if (s->wrap[0] == WRAP_CLAMP_TO_BORDER ||
               s->wrap[1] == WRAP_CLAMP_TO_BORDER ||
               s->wrap[2] == WRAP_CLAMP_TO_BORDER) {
        /* The first values in an entry are 4 numbers with 32 bits */
        border += (uint64_t)extract32(d[2], 7, 25) << 7;
        for (int i = 0; i < 4; i++) {
            s->border[i].u = adreno_ldl(g, border + i * 4);
        }
    }
}

static void fetch_texel(QcomAdreno3d *g, const Texture *t,
                        const TexLevel *level, int x, int y, int z,
                        unsigned sample, AdrenoValue value[4])
{
    AdrenoSurface surface = level->surface;
    const uint8_t *p;

    if (surface.mode == TILE6_2) {
        /* Reads from the render target in GMEM, which only has a bin of it */
        uint32_t offset = g->gpu->regs[REG_TPL1_WINDOW_OFFSET];

        x -= extract32(offset, 0, 14);
        y -= extract32(offset, 16, 14);
        if (x < 0 || y < 0) {
            memset(value, 0, 4 * sizeof(*value));
            return;
        }
    }
    surface.base += (uint64_t)z * level->layer_size;
    p = adreno_pixel(g, &surface, x, y, sample, false);
    if (t->rgba8) {
        for (int i = 0; i < 4; i++) {
            value[i].f = p[i] * (1 / 255.0f);
        }
    } else {
        qcom_adreno_unpack(t->format, t->swap, t->srgb, p, value);
    }
}

/* Returns a negative value for the border */
static int wrap_coord(int x, int size, unsigned mode)
{
    if (x >= 0 && x < size) {
        return x;
    }
    switch (mode) {
    case WRAP_REPEAT:
        x %= size;
        return x < 0 ? x + size : x;
    case WRAP_MIRROR_REPEAT:
        x %= size * 2;
        x = x < 0 ? x + size * 2 : x;
        return x < size ? x : size * 2 - 1 - x;
    case WRAP_CLAMP_TO_BORDER:
        return -1;
    case WRAP_MIRROR_CLAMP:
        return MIN(x < 0 ? -1 - x : x, size - 1);
    default:
        return x < 0 ? 0 : size - 1;
    }
}

static bool compare_ref(unsigned func, float ref, float value)
{
    switch (func) {
    case 0:
        return false;
    case 1:
        return ref < value;
    case 2:
        return ref == value;
    case 3:
        return ref <= value;
    case 4:
        return ref > value;
    case 5:
        return ref != value;
    case 6:
        return ref >= value;
    default:
        return true;
    }
}

/* A texel with the settings of the sampler applied */
static void sample_texel(QcomAdreno3d *g, const Texture *t, const Sampler *s,
                         const TexLevel *level, int x, int y, int z,
                         const float *ref, AdrenoValue value[4])
{
    x = wrap_coord(x, level->width, t->type == TEX_CUBE ? WRAP_CLAMP_TO_EDGE :
                                    s->wrap[0]);
    y = wrap_coord(y, level->height, t->type == TEX_CUBE ? WRAP_CLAMP_TO_EDGE :
                                     s->wrap[1]);
    if (t->type == TEX_3D) {
        z = wrap_coord(z, level->depth, s->wrap[2]);
    }
    if (x < 0 || y < 0 || z < 0) {
        memcpy(value, s->border, 4 * sizeof(*value));
    } else {
        fetch_texel(g, t, level, x, y, z, 0, value);
    }
    if (ref) {
        value[0].f = compare_ref(s->compare, *ref, value[0].f);
    }
}

static int floor_to_int(float f)
{
    /* Far out of any image, but without an overflow. Also for NaN. */
    return f >= -1e6f && f <= 1e6f ? (int)floorf(f) : f > 0 ? 1000000 : 0;
}

static void sample_level(QcomAdreno3d *g, const Texture *t, const Sampler *s,
                         const TexLevel *level, unsigned filter,
                         const float coord[3], int layer, const float *ref,
                         AdrenoValue result[4])
{
    float u = coord[0], v = coord[1], w = coord[2];
    float fx, fy, fz;
    int x, y, z = layer;

    if (!s->unnormalized) {
        u *= level->width;
        v *= level->height;
    }
    if (t->type == TEX_3D) {
        w *= level->depth;
    }
    if (filter == FILTER_NEAREST || t->is_int) {
        sample_texel(g, t, s, level, floor_to_int(u), floor_to_int(v),
                     t->type == TEX_3D ? floor_to_int(w) : z, ref, result);
        return;
    }
    /* The hardware has 8 bits for the fraction */
    u = floorf((u - 0.5f) * 256 + 0.5f) / 256;
    v = floorf((v - 0.5f) * 256 + 0.5f) / 256;
    x = floor_to_int(u);
    y = floor_to_int(v);
    fx = u - floorf(u);
    fy = v - floorf(v);
    fz = 0;
    if (t->type == TEX_3D) {
        w -= 0.5f;
        z = floor_to_int(w);
        fz = w - floorf(w);
    }
    for (int c = 0; c < 4; c++) {
        result[c].f = 0;
    }
    for (int n = 0; n < (t->type == TEX_3D ? 8 : 4); n++) {
        float weight = (n & 1 ? fx : 1 - fx) * (n & 2 ? fy : 1 - fy);
        AdrenoValue texel[4];

        if (t->type == TEX_3D) {
            weight *= n & 4 ? fz : 1 - fz;
        }
        if (!(weight > 0)) {
            continue;
        }
        sample_texel(g, t, s, level, x + (n & 1), y + (n >> 1 & 1),
                     z + (n >> 2), ref, texel);
        for (int c = 0; c < 4; c++) {
            result[c].f += texel[c].f * weight;
        }
    }
}

/* Choose a face and the coordinates in it */
static int cube_face(const float in[3], float out[2])
{
    float x = in[0], y = in[1], z = in[2];
    float ax = fabsf(x), ay = fabsf(y), az = fabsf(z);
    float s, t, major;
    int face;

    if (az >= ax && az >= ay) {
        face = z < 0 ? 5 : 4;
        major = az;
        s = z < 0 ? -x : x;
        t = -y;
    } else if (ay >= ax) {
        face = y < 0 ? 3 : 2;
        major = ay;
        s = x;
        t = y < 0 ? -z : z;
    } else {
        face = x < 0 ? 1 : 0;
        major = ax;
        s = x < 0 ? z : -z;
        t = -y;
    }
    out[0] = (s / major + 1) * 0.5f;
    out[1] = (t / major + 1) * 0.5f;
    return face;
}

static void apply_swizzle(const Texture *t, const AdrenoValue value[4],
                          AdrenoTexArgs *a, unsigned lane)
{
    for (int c = 0; c < 4; c++) {
        AdrenoValue v;

        if (t->swizzle[c] < 4) {
            v = value[t->swizzle[c]];
        } else if (t->swizzle[c] == 5) {
            if (t->is_int) {
                v.u = 1;
            } else {
                v.f = 1;
            }
        } else {
            v.u = 0;
        }
        a->result[c].u[lane] = v.u;
    }
}

static float quad_lod(const AdrenoTexArgs *a, const Texture *t,
                      const Sampler *s, const float coord[4][3],
                      const uint32_t *d, unsigned lane)
{
    float size[3] = {
        s->unnormalized ? 1 : extract32(d[1], 0, 15),
        s->unnormalized ? 1 : extract32(d[1], 15, 15),
        t->type == TEX_3D ? t->layers : 0,
    };
    float dx = 0, dy = 0, rho;

    for (int i = 0; i < 3; i++) {
        float gx, gy;

        if (a->lod_mode == LOD_GRADIENT) {
            gx = i < 2 ? a->grad[i].f[lane] : 0;
            gy = i < 2 ? a->grad[2 + i].f[lane] : 0;
        } else {
            gx = coord[1][i] - coord[0][i];
            gy = coord[2][i] - coord[0][i];
        }
        gx *= size[i];
        gy *= size[i];
        dx += gx * gx;
        dy += gy * gy;
    }
    rho = MAX(dx, dy);
    return rho > 0 ? 0.5f * log2f(rho) : -128;
}

static void do_sample(QcomAdreno3d *g, AdrenoTexArgs *a, Texture *t,
                      const Sampler *s, unsigned quad)
{
    float coord[4][3];
    int face[4] = { 0 };
    float lod_quad = 0;

    for (int i = 0; i < 4; i++) {
        unsigned lane = quad * 4 + i;

        for (int c = 0; c < 3; c++) {
            coord[i][c] = c < 2 || a->is_3d ? a->coord[c].f[lane] : 0;
        }
        if (t->type == TEX_CUBE) {
            face[i] = cube_face(coord[i], coord[i]);
            coord[i][2] = 0;
        }
    }
    if (a->lod_mode == LOD_IMPLICIT || a->lod_mode == LOD_BIAS) {
        lod_quad = quad_lod(a, t, s, coord, t->descriptor, quad * 4);
    }
    for (int i = 0; i < 4; i++) {
        unsigned lane = quad * 4 + i;
        const TexLevel *level;
        AdrenoValue value[4];
        float lod = lod_quad, ref = 0;
        unsigned filter;
        int layer = 0;

        if (!a->mask[lane]) {
            continue;
        }
        switch (a->lod_mode) {
        case LOD_BIAS:
            lod += a->lod.f[lane];
            break;
        case LOD_EXPLICIT:
            lod = a->lod.f[lane];
            break;
        case LOD_GRADIENT:
            lod = quad_lod(a, t, s, coord, t->descriptor, lane);
            break;
        case LOD_ZERO:
            lod = 0;
            break;
        case LOD_IMPLICIT:
            break;
        }
        if (a->op == TEX_LOD) {
            /* The first one is clamped. Both have 8 bits of fraction. */
            float clamped = fminf(fmaxf(lod, s->min_lod),
                                  fminf(s->max_lod, t->levels - 1));

            a->result[0].i[lane] = clamped * 256;
            a->result[1].i[lane] = lod * 256;
            continue;
        }
        lod = fminf(fmaxf(lod + s->bias, s->min_lod), s->max_lod);
        filter = lod > 0 ? s->min : s->mag;
        lod = fminf(fmaxf(lod, 0), t->levels - 1);
        if (a->is_array) {
            layer = floor_to_int(a->layer.f[lane] + 0.5f);
        }
        if (t->type == TEX_CUBE) {
            layer = layer * 6 + face[i];
        }
        layer = MIN(MAX(layer, 0), (int)t->layers *
                                   (t->type == TEX_CUBE ? 6 : 1) - 1);
        if (a->is_shadow) {
            ref = a->ref.f[lane];
        }
        if (a->op == TEX_GATHER) {
            static const uint8_t order[4][2] = {
                { 0, 1 }, { 1, 1 }, { 1, 0 }, { 0, 0 },
            };
            float u = coord[i][0], v = coord[i][1];
            unsigned c = t->swizzle[a->component];

            level = get_level(g, t, 0);
            u = u * (s->unnormalized ? 1 : level->width) - 0.5f;
            v = v * (s->unnormalized ? 1 : level->height) - 0.5f;
            for (int n = 0; n < 4; n++) {
                sample_texel(g, t, s, level,
                             floor_to_int(u) + order[n][0] +
                             a->offset[0].i[lane],
                             floor_to_int(v) + order[n][1] +
                             a->offset[1].i[lane],
                             layer, a->is_shadow ? &ref : NULL, value);
                if (c < 4) {
                    a->result[n].u[lane] = value[c].u;
                } else if (t->is_int) {
                    a->result[n].u[lane] = c == 5;
                } else {
                    a->result[n].f[lane] = c == 5;
                }
            }
            continue;
        }
        if (s->mip_linear && lod > 0 && t->levels > 1 && !t->is_int) {
            unsigned n = lod;
            float fraction = lod - n;

            level = get_level(g, t, n);
            sample_level(g, t, s, level, filter, coord[i], layer,
                         a->is_shadow ? &ref : NULL, value);
            if (fraction > 0) {
                AdrenoValue next[4];

                level = get_level(g, t, n + 1);
                sample_level(g, t, s, level, filter, coord[i], layer,
                             a->is_shadow ? &ref : NULL, next);
                for (int c = 0; c < 4; c++) {
                    value[c].f += (next[c].f - value[c].f) * fraction;
                }
            }
        } else {
            level = get_level(g, t, lod + 0.5f);
            if (a->offset[0].i[lane] || a->offset[1].i[lane]) {
                coord[i][0] += a->offset[0].i[lane] /
                               (s->unnormalized ? 1 : (float)level->width);
                coord[i][1] += a->offset[1].i[lane] /
                               (s->unnormalized ? 1 : (float)level->height);
            }
            sample_level(g, t, s, level, filter, coord[i], layer,
                         a->is_shadow ? &ref : NULL, value);
        }
        apply_swizzle(t, value, a, lane);
    }
}

static void do_fetch(QcomAdreno3d *g, AdrenoTexArgs *a, Texture *t,
                     unsigned lane)
{
    int n = a->lod_mode == LOD_EXPLICIT ? a->lod.i[lane] : 0;
    int x = a->coord[0].i[lane] + a->offset[0].i[lane];
    int y = t->type == TEX_BUFFER ? 0 :
            a->coord[1].i[lane] + a->offset[1].i[lane];
    int z = a->is_3d ? a->coord[2].i[lane] : a->is_array ?
            a->layer.i[lane] : 0;
    AdrenoValue value[4] = { 0 };
    const TexLevel *level;

    if (n >= 0 && n < t->levels) {
        level = get_level(g, t, n);
        if (x >= 0 && x < level->width && y >= 0 && y < level->height &&
            z >= 0 && z < level->depth) {
            fetch_texel(g, t, level, x, y, z,
                        a->sample.u[lane] % t->samples, value);
        }
    }
    apply_swizzle(t, value, a, lane);
}

static void do_size(AdrenoTexArgs *a, const Texture *t, unsigned lane)
{
    unsigned n = MIN(a->lod.u[lane], MAX_LEVELS - 1);
    uint32_t width = extract32(t->descriptor[1], 0, 15);
    uint32_t height = extract32(t->descriptor[1], 15, 15);

    if (t->type == TEX_BUFFER) {
        width |= height << 15;
        height = 1;
    }
    a->result[0].u[lane] = minify(width, n);
    a->result[1].u[lane] = minify(height, n);
    a->result[2].u[lane] = t->type == TEX_3D ? minify(t->layers, n) :
                           t->layers;
    a->result[3].u[lane] = t->levels;
}

/* All lanes use few textures, mostly one */
#define NUM_CACHED              4

void qcom_adreno_texture(QcomAdreno3d *g, AdrenoTexArgs *a)
{
    Texture textures[NUM_CACHED];
    Sampler samplers[NUM_CACHED];
    unsigned num_textures = 0, num_samplers = 0;

    for (int quad = 0; quad < LANES / 4; quad++) {
        Texture *t = NULL;
        Sampler *s = NULL;
        int first = -1;

        for (int i = 0; i < 4; i++) {
            if (a->mask[quad * 4 + i]) {
                first = quad * 4 + i;
                break;
            }
        }
        if (first < 0) {
            continue;
        }
        for (int i = 0; i < MIN(num_textures, NUM_CACHED); i++) {
            if (textures[i].descriptor == a->texture[first]) {
                t = &textures[i];
            }
        }
        if (!t) {
            t = &textures[num_textures++ % NUM_CACHED];
            init_texture(g, t, a->texture[first]);
        }
        if (a->op == TEX_FETCH || a->op == TEX_SIZE) {
            for (int i = 0; i < 4; i++) {
                unsigned lane = quad * 4 + i;

                if (!a->mask[lane]) {
                    continue;
                }
                if (a->op == TEX_FETCH) {
                    do_fetch(g, a, t, lane);
                } else {
                    do_size(a, t, lane);
                }
            }
            continue;
        }
        for (int i = 0; i < MIN(num_samplers, NUM_CACHED); i++) {
            if (samplers[i].descriptor == a->sampler[first]) {
                s = &samplers[i];
            }
        }
        if (!s) {
            s = &samplers[num_samplers++ % NUM_CACHED];
            init_sampler(g, s, a->sampler[first]);
        }
        do_sample(g, a, t, s, quad);
    }
}
