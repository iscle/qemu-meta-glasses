/*
 * Qualcomm Adreno 600 series GPU: graphics pipeline
 *
 * This draws when the command processor (CP) has a packet for it, in the same
 * way as the hardware: the CP loads constants and descriptors, vertex shaders
 * write to a buffer for the interpolation (VPC), triangles become quads of
 * pixels, and fragment shaders make values for them, which are tested and
 * blended. The target is in memory, or in the memory of the GPU (GMEM), which
 * has a part of the image ("bin") at a time. The registers are documented in
 * Mesa (src/freedreno/registers/adreno/a6xx.xml).
 *
 * The hardware finds out in a pass before the others which triangles are
 * visible in a bin. Here each bin draws all of them, and clips them.
 *
 * Missing: geometry and tessellation shaders, transform feedback, compute
 * shaders, shading per sample, logic operations, and more than one layer.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "migration/vmstate.h"
#include "qcom_adreno_3d.h"
#include "trace.h"

#include <math.h>

#define MAX_TARGETS             8
#define MAX_SAMPLES             8
#define MAX_ATTRIBUTES          32
#define MAX_OUTPUTS             32
#define VPC_SIZE                128
#define NUM_QUADS               (LANES / 4)
/* New vertices from clipping which the pixels of a wave can use */
#define MAX_CLIPPED             128
/* Vertices to shade before the assembly */
#define VERTEX_BATCH            4096

#define SUBPIXELS               256

enum {
    PRIM_LINELIST               = 2,
    PRIM_LINESTRIP              = 3,
    PRIM_TRILIST                = 4,
    PRIM_TRIFAN                 = 5,
    PRIM_TRISTRIP               = 6,
    PRIM_LINELOOP               = 7,
    PRIM_RECTLIST               = 8,
    PRIM_POINTLIST              = 9,
};

enum {
    SOURCE_DMA                  = 0,
    SOURCE_IMMEDIATE            = 1,
    SOURCE_AUTO_INDEX           = 2,
};

enum {
    BUFFERS_IN_GMEM             = 0,
};

enum {
    RENDERING_PASS              = 0,
    BINNING_PASS                = 1,
};

enum {
    DEPTH_NONE                  = 0,
    DEPTH_16                    = 1,
    DEPTH_24_8                  = 2,
    DEPTH_32                    = 4,
};

enum {
    RESOLVE_STORE,
    RESOLVE_STORE_AND_CLEAR,
    RESOLVE_CLEAR,
    RESOLVE_LOAD,
};

typedef struct Attribute {
    uint64_t base;
    uint32_t size;
    uint32_t stride;
    uint32_t offset;
    uint32_t step;
    uint8_t format;
    uint8_t swap;
    uint8_t reg;
    uint8_t mask;
    bool instanced;
} Attribute;

typedef struct Output {
    uint8_t reg;
    uint8_t mask;
    uint8_t loc;
} Output;

typedef struct Target {
    AdrenoSurface surface;
    uint8_t format;
    uint8_t swap;
    uint8_t reg;
    uint8_t write;              /* mask of components */
    uint32_t write_bits;        /* the same for a pixel with 32 bits */
    uint8_t shift[4];
    bool half;
    bool srgb;
    bool is_int;
    bool is_rgba8;              /* in any order */
    bool blend;
    bool blend_alpha;
    uint32_t blend_control;
} Target;

typedef struct Rect {
    int x0, y0, x1, y1;         /* the end is outside */
} Rect;

/* Vertex on the screen */
typedef struct Vertex {
    float x, y, z, w;           /* w: 1 / W */
    const uint32_t *vpc;
} Vertex;

struct AdrenoDraw {
    QcomAdreno3d *g;
    uint32_t *regs;

    /* Vertices */
    const Ir3Shader *vs;
    unsigned num_attributes;
    Attribute attribute[MAX_ATTRIBUTES];
    unsigned num_outputs;
    Output output[MAX_OUTPUTS];
    unsigned stride;            /* of the data of a vertex, in dwords */
    unsigned position;          /* in there */
    int point_size;

    /* Triangles */
    Rect scissor;
    uint32_t cl_cntl;
    uint32_t su_cntl;
    float viewport[6];
    bool swap_axes;
    float z_min, z_max;
    unsigned num_clipped;
    uint32_t clipped[MAX_CLIPPED][VPC_SIZE + 4];

    /* Samples */
    unsigned samples;
    uint32_t sample_mask;
    int sample_x[MAX_SAMPLES], sample_y[MAX_SAMPLES];

    /* Depth and stencil */
    int offset_x, offset_y;     /* of the bin */
    bool test;
    bool late_test;
    uint32_t depth_cntl;
    uint32_t stencil_cntl;
    unsigned depth_format;
    AdrenoSurface depth;
    AdrenoSurface stencil;
    float depth_bounds[2];
    bool separate_stencil;

    /* Pixels */
    const Ir3Shader *fs;
    unsigned num_targets;
    Target target[MAX_TARGETS];
    float blend_constant[4];
    uint32_t prog_id[3];
    bool is_point;
    uint8_t interp[VPC_SIZE];
    uint8_t point_interp[VPC_SIZE];
    bool to_coverage;
    bool to_one;

    /* Quads which wait for the shader */
    unsigned num_quads;
    uint32_t quad_pos[NUM_QUADS];       /* Y << 16 | X */
    bool front[NUM_QUADS];
    uint8_t coverage[LANES];
    Ir3Vec ij[2][2];                    /* with perspective, and without */
    Ir3Vec z;
    Ir3Vec w;
    float sample_dz[NUM_QUADS][MAX_SAMPLES];
    Ir3Wave wave;
};

static Rect intersect(Rect a, Rect b)
{
    return (Rect) {
        MAX(a.x0, b.x0), MAX(a.y0, b.y0), MIN(a.x1, b.x1), MIN(a.y1, b.y1),
    };
}

/* Two registers with the first and the last pixel */
static Rect get_rect(const uint32_t *regs)
{
    return (Rect) {
        extract32(regs[0], 0, 16), extract32(regs[0], 16, 16),
        extract32(regs[1], 0, 16) + 1, extract32(regs[1], 16, 16) + 1,
    };
}

/* The same four pixels of all surfaces: pointers to their first samples */
static void quad_pointers(QcomAdreno3d *g, const AdrenoSurface *s, int x,
                          int y, unsigned sample, bool write, uint8_t *p[4])
{
    unsigned size = s->cpp * s->samples;

    p[0] = adreno_pixel(g, s, x, y, sample, write);
    p[1] = p[0] + size;
    p[2] = s->mode == TILE6_3 ? p[0] + size * 2 :
           adreno_pixel(g, s, x, y + 1, sample, write);
    p[3] = p[2] + size;
}

/* Depth and stencil */

static bool compare(unsigned func, uint32_t ref, uint32_t value)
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

static uint8_t stencil_op(unsigned op, uint8_t value, uint8_t ref)
{
    switch (op) {
    case 1:
        return 0;
    case 2:
        return ref;
    case 3:
        return value == 0xff ? value : value + 1;
    case 4:
        return value == 0 ? value : value - 1;
    case 5:
        return ~value;
    case 6:
        return value + 1;
    case 7:
        return value - 1;
    default:
        return value;
    }
}

/* Order of numbers as with floating point: all positive here */
static uint32_t depth_to_bits(unsigned format, float z)
{
    AdrenoValue v = { .f = z };

    switch (format) {
    case DEPTH_16:
        return !(z > 0) ? 0 : z >= 1 ? 0xffff : lrintf(z * 65535.0f);
    case DEPTH_32:
        return z > 0 ? v.u : 0;
    default:
        return !(z > 0) ? 0 : z >= 1 ? 0xffffff : lrint(z * 16777215.0);
    }
}

/* Test a sample, and change the buffers */
static bool test_sample(AdrenoDraw *d, uint8_t *pd, uint8_t *ps, float z,
                        bool front, int ref_override)
{
    uint32_t cntl = d->stencil_cntl, old = 0, value = 0;
    bool pass = true;

    if (d->depth_format == DEPTH_16) {
        old = lduw_le_p(pd);
    } else if (d->depth_format == DEPTH_24_8) {
        old = ldl_le_p(pd) & 0xffffff;
    } else if (d->depth_format == DEPTH_32) {
        old = ldl_le_p(pd);
    }
    if (d->depth_cntl & BIT(0) && d->depth_format) {
        value = depth_to_bits(d->depth_format, z);
        pass = compare(extract32(d->depth_cntl, 2, 3), value, old);
    }
    if (d->depth_cntl & BIT(7) && d->depth_format) {
        pass = pass && old >= depth_to_bits(d->depth_format,
                                            d->depth_bounds[0]) &&
               old <= depth_to_bits(d->depth_format, d->depth_bounds[1]);
    }
    if (cntl & BIT(0)) {
        bool back = !front && cntl & BIT(1);
        unsigned shift = back ? 8 : 0;
        uint32_t ops = back ? cntl >> 20 : cntl >> 8;
        uint8_t ref = d->regs[REG_RB_STENCIL_REF_CNTL] >> shift;
        uint8_t mask = d->regs[REG_RB_STENCIL_MASK] >> shift;
        uint8_t write = d->regs[REG_RB_STENCIL_WRITE_MASK] >> shift;
        uint8_t s, new;
        bool stencil_pass;

        if (ref_override >= 0) {
            ref = ref_override;
        }
        s = d->separate_stencil ? *ps : pd[3];
        stencil_pass = compare(ops & 7, ref & mask, s & mask);
        new = stencil_op(!stencil_pass ? extract32(ops, 3, 3) :
                         pass ? extract32(ops, 6, 3) : extract32(ops, 9, 3),
                         s, ref);
        new = (new & write) | (s & ~write);
        if (new != s) {
            *(d->separate_stencil ? ps : pd + 3) = new;
        }
        pass = pass && stencil_pass;
    }
    if (pass && (d->depth_cntl & 3) == 3) {
        if (d->depth_format == DEPTH_16) {
            stw_le_p(pd, value);
        } else if (d->depth_format == DEPTH_24_8) {
            stl_le_p(pd, (ldl_le_p(pd) & 0xff000000) | value);
        } else if (d->depth_format == DEPTH_32) {
            stl_le_p(pd, value);
        }
    }
    return pass;
}

/* Returns whether there is anything left */
static bool test_quad(AdrenoDraw *d, unsigned quad, const uint32_t *refs)
{
    int x = (d->quad_pos[quad] & 0xffff) - d->offset_x;
    int y = (d->quad_pos[quad] >> 16) - d->offset_y;
    uint8_t *cov = &d->coverage[quad * 4];
    uint8_t any = 0;

    for (int s = 0; s < d->samples; s++) {
        uint8_t *pd[4] = { NULL }, *ps[4] = { NULL };

        if (d->depth_format) {
            quad_pointers(d->g, &d->depth, x, y, s, true, pd);
        }
        if (d->separate_stencil) {
            quad_pointers(d->g, &d->stencil, x, y, s, true, ps);
        }
        for (int i = 0; i < 4; i++) {
            if (cov[i] & BIT(s) &&
                !test_sample(d, pd[i], ps[i], d->z.f[quad * 4 + i] +
                             d->sample_dz[quad][s], d->front[quad],
                             refs ? refs[quad * 4 + i] & 0xff : -1)) {
                cov[i] &= ~BIT(s);
            }
            any |= cov[i];
        }
    }
    return any;
}

static void count_samples(AdrenoDraw *d, unsigned quad)
{
    if (!(d->regs[REG_RB_SAMPLE_COUNTER_CNTL] & 1)) {
        for (int i = 0; i < 4; i++) {
            d->g->sample_count += ctpop8(d->coverage[quad * 4 + i]);
        }
    }
}

/* Blending */

typedef struct Colors {
    Ir3Vec c[4];
} Colors;

static void blend_factor(const AdrenoDraw *d, unsigned factor, int c,
                         const Colors *src, const Colors *dst,
                         const Colors *src1, float *f)
{
    const float *v;
    bool invert = factor & 1;

    switch (factor) {
    case 0:
    case 1:
        FOR_LANES(i) {
            f[i] = factor;
        }
        return;
    case 4:
    case 5:
        v = src->c[c].f;
        break;
    case 6:
    case 7:
        v = src->c[3].f;
        break;
    case 8:
    case 9:
        v = dst->c[c].f;
        break;
    case 10:
    case 11:
        v = dst->c[3].f;
        break;
    case 12:
    case 13:
    case 14:
    case 15:
        {
            float k = d->blend_constant[factor < 14 ? c : 3];

            FOR_LANES(i) {
                f[i] = invert ? 1 - k : k;
            }
        }
        return;
    case 16:
        FOR_LANES(i) {
            float a = src->c[3].f[i], b = 1 - dst->c[3].f[i];

            f[i] = c == 3 ? 1 : a < b ? a : b;
        }
        return;
    case 20:
    case 21:
        v = src1->c[c].f;
        break;
    case 22:
    case 23:
        v = src1->c[3].f;
        break;
    default:
        FOR_LANES(i) {
            f[i] = 0;
        }
        return;
    }
    if (invert) {
        FOR_LANES(i) {
            f[i] = 1 - v[i];
        }
    } else {
        memcpy(f, v, LANES * sizeof(*f));
    }
}

static void blend(const AdrenoDraw *d, const Target *t, Colors *src,
                  const Colors *dst, const Colors *src1)
{
    Colors out;

    for (int c = 0; c < 4; c++) {
        uint32_t control = c < 3 ? t->blend_control : t->blend_control >> 16;
        unsigned op = extract32(control, 5, 3);
        const float *s = src->c[c].f, *e = dst->c[c].f;
        float *o = out.c[c].f;
        float fs[LANES], fd[LANES];

        if (!(c < 3 ? t->blend : t->blend_alpha)) {
            memcpy(o, s, LANES * sizeof(*o));
            continue;
        }
        blend_factor(d, extract32(control, 0, 5), c, src, dst, src1, fs);
        blend_factor(d, extract32(control, 8, 5), c, src, dst, src1, fd);
        switch (op) {
        case 0:
            FOR_LANES(i) {
                o[i] = s[i] * fs[i] + e[i] * fd[i];
            }
            break;
        case 1:
            FOR_LANES(i) {
                o[i] = s[i] * fs[i] - e[i] * fd[i];
            }
            break;
        case 2:
            FOR_LANES(i) {
                o[i] = e[i] * fd[i] - s[i] * fs[i];
            }
            break;
        case 3:
            FOR_LANES(i) {
                o[i] = s[i] < e[i] ? s[i] : e[i];
            }
            break;
        default:
            FOR_LANES(i) {
                o[i] = s[i] > e[i] ? s[i] : e[i];
            }
            break;
        }
    }
    *src = out;
}

static void clamp_colors(Colors *colors)
{
    for (int c = 0; c < 4; c++) {
        float *f = colors->c[c].f;

        FOR_LANES(i) {
            f[i] = f[i] > 0 ? f[i] : 0;
            f[i] = f[i] < 1 ? f[i] : 1;
        }
    }
}

static void get_colors(const Ir3Wave *w, const Target *t, Colors *colors)
{
    for (int c = 0; c < 4; c++) {
        if (t->is_int) {
            qcom_adreno_ir3_get_uint(w, t->reg + c, t->half, colors->c[c].u);
            if (t->half && qcom_adreno_formats[t->format].type == TYPE_SINT) {
                FOR_LANES(i) {
                    colors->c[c].i[i] = (int16_t)colors->c[c].u[i];
                }
            }
        } else {
            qcom_adreno_ir3_get_float(w, t->reg + c, t->half, colors->c[c].f);
        }
    }
}

/* Put the colors of one sample of all pixels into the target */
static void write_rgba8(AdrenoDraw *d, const Target *t, unsigned sample,
                        Colors *src, const Colors *src1)
{
    uint32_t pixels[LANES], out[LANES];
    bool read = t->blend || t->blend_alpha || t->write_bits != UINT32_MAX;
    uint8_t *p[4];

    if (read) {
        for (int quad = 0; quad < d->num_quads; quad++) {
            quad_pointers(d->g, &t->surface,
                          (d->quad_pos[quad] & 0xffff) - d->offset_x,
                          (d->quad_pos[quad] >> 16) - d->offset_y, sample,
                          false, p);
            for (int i = 0; i < 4; i++) {
                pixels[quad * 4 + i] = ldl_le_p(p[i]);
            }
        }
        for (int i = d->num_quads * 4; i < LANES; i++) {
            pixels[i] = 0;
        }
    }
    if (t->blend || t->blend_alpha) {
        Colors dst;

        for (int c = 0; c < 4; c++) {
            unsigned shift = t->shift[c];

            FOR_LANES(i) {
                dst.c[c].f[i] = (pixels[i] >> shift & 0xff) * (1 / 255.0f);
            }
        }
        blend(d, t, src, &dst, src1);
        clamp_colors(src);
    }
    FOR_LANES(i) {
        out[i] = 0;
    }
    for (int c = 0; c < 4; c++) {
        unsigned shift = t->shift[c];
        const float *f = src->c[c].f;

        FOR_LANES(i) {
            out[i] |= (uint32_t)(int32_t)(f[i] * 255.0f + 0.5f) << shift;
        }
    }
    if (t->write_bits != UINT32_MAX) {
        FOR_LANES(i) {
            out[i] = (out[i] & t->write_bits) | (pixels[i] & ~t->write_bits);
        }
    }
    for (int quad = 0; quad < d->num_quads; quad++) {
        const uint8_t *cov = &d->coverage[quad * 4];

        if (!((cov[0] | cov[1] | cov[2] | cov[3]) & BIT(sample))) {
            continue;
        }
        quad_pointers(d->g, &t->surface,
                      (d->quad_pos[quad] & 0xffff) - d->offset_x,
                      (d->quad_pos[quad] >> 16) - d->offset_y, sample, true,
                      p);
        for (int i = 0; i < 4; i++) {
            if (cov[i] & BIT(sample)) {
                stl_le_p(p[i], out[quad * 4 + i]);
            }
        }
    }
}

static void write_other(AdrenoDraw *d, const Target *t, unsigned sample,
                        Colors *src, const Colors *src1)
{
    Colors dst;
    uint8_t *p[4];

    memset(&dst, 0, sizeof(dst));
    for (int quad = 0; quad < d->num_quads; quad++) {
        quad_pointers(d->g, &t->surface,
                      (d->quad_pos[quad] & 0xffff) - d->offset_x,
                      (d->quad_pos[quad] >> 16) - d->offset_y, sample, false,
                      p);
        for (int i = 0; i < 4; i++) {
            AdrenoValue v[4];

            qcom_adreno_unpack(t->format, t->swap, t->srgb, p[i], v);
            for (int c = 0; c < 4; c++) {
                dst.c[c].u[quad * 4 + i] = v[c].u;
            }
        }
    }
    if (!t->is_int) {
        blend(d, t, src, &dst, src1);
    }
    for (int quad = 0; quad < d->num_quads; quad++) {
        const uint8_t *cov = &d->coverage[quad * 4];

        if (!((cov[0] | cov[1] | cov[2] | cov[3]) & BIT(sample))) {
            continue;
        }
        quad_pointers(d->g, &t->surface,
                      (d->quad_pos[quad] & 0xffff) - d->offset_x,
                      (d->quad_pos[quad] >> 16) - d->offset_y, sample, true,
                      p);
        for (int i = 0; i < 4; i++) {
            AdrenoValue v[4];

            if (!(cov[i] & BIT(sample))) {
                continue;
            }
            for (int c = 0; c < 4; c++) {
                v[c].u = t->write & BIT(c) ? src->c[c].u[quad * 4 + i] :
                                             dst.c[c].u[quad * 4 + i];
            }
            qcom_adreno_pack(t->format, t->swap, t->srgb, v, p[i]);
        }
    }
}

static void write_target(AdrenoDraw *d, unsigned n)
{
    const Target *t = &d->target[n];
    AdrenoFormatType type = qcom_adreno_formats[t->format].type;
    Colors src, src1, copy;

    get_colors(&d->wave, t, &src);
    if (n == 0 && d->regs[REG_RB_PS_OUTPUT_CNTL] & 1 && t[1].reg != REG_NONE) {
        Target second = *t;

        second.reg = extract32(d->regs[REG_SP_PS_OUTPUT + 1], 0, 8);
        second.half = extract32(d->regs[REG_SP_PS_OUTPUT + 1], 8, 1);
        get_colors(&d->wave, &second, &src1);
    } else {
        memset(&src1, 0, sizeof(src1));
    }
    if (d->to_one && !t->is_int) {
        FOR_LANES(i) {
            src.c[3].f[i] = 1;
        }
    }
    if (type == TYPE_UNORM) {
        clamp_colors(&src);
        clamp_colors(&src1);
    }
    for (int s = 0; s < d->samples; s++) {
        copy = src;
        if (t->is_rgba8) {
            write_rgba8(d, t, s, &copy, &src1);
        } else {
            write_other(d, t, s, &copy, &src1);
        }
    }
}

/* Pixels */

static void set_reg(Ir3Wave *w, unsigned reg, const Ir3Vec *v)
{
    if (reg < REG_NONE) {
        w->r[reg] = *v;
    }
}

static void set_half_reg(Ir3Wave *w, unsigned reg, const Ir3Vec *v)
{
    unsigned shift = (reg & 1) * 16;

    if (reg < REG_NONE) {
        FOR_LANES(i) {
            w->r[reg / 2].u[i] = deposit32(w->r[reg / 2].u[i], shift, 16,
                                           v->u[i]);
        }
    }
}

/* Textures which the hardware samples before it starts the shader */
static void prefetch_textures(AdrenoDraw *d)
{
    unsigned count = extract32(d->regs[REG_SP_PS_INITIAL_TEX_LOAD_CNTL], 0, 3);
    Ir3Wave *w = &d->wave;

    for (int n = 0; n < MIN(count, 4); n++) {
        uint32_t cmd = d->regs[REG_SP_PS_INITIAL_TEX_LOAD + n];
        unsigned loc = extract32(cmd, 0, 7);
        unsigned dst = extract32(cmd, 16, 6);
        bool persp = extract32(d->prog_id[1], 0, 8) != REG_NONE;
        const Ir3Vec *ij = d->ij[persp ? 0 : 1];
        AdrenoTexArgs t = { .op = TEX_SAMPLE, .lod_mode = LOD_IMPLICIT };

        if (extract32(cmd, 28, 1) || extract32(cmd, 29, 3) != 1) {
            qemu_log_mask(LOG_UNIMP, "qcom-adreno: texture prefetch 0x%08x\n",
                          cmd);
        }
        for (int quad = 0; quad < d->num_quads; quad++) {
            const uint32_t *const *v = w->vertex[quad];

            for (int i = quad * 4; i < quad * 4 + 4; i++) {
                for (int c = 0; c < 2; c++) {
                    AdrenoValue a = { .u = v[1][loc + c] };
                    AdrenoValue b = { .u = v[2][loc + c] };
                    AdrenoValue e = { .u = v[3][loc + c] };

                    t.coord[c].f[i] = a.f + (b.f - a.f) * ij[0].f[i] +
                                      (e.f - a.f) * ij[1].f[i];
                }
                t.mask[i] = UINT32_MAX;
                t.texture[i] = &d->g->textures[STAGE_FS]
                    [extract32(cmd, 11, 5) * TEXTURE_DWORDS];
                t.sampler[i] = &d->g->samplers[STAGE_FS]
                    [extract32(cmd, 7, 4) * SAMPLER_DWORDS];
            }
        }
        qcom_adreno_texture(d->g, &t);
        for (int c = 0; c < 4; c++) {
            if (!extract32(cmd, 22 + c, 1)) {
                continue;
            }
            if (extract32(cmd, 26, 1)) {
                FOR_LANES(i) {
                    uint8_t half[8];
                    AdrenoValue v[4] = { { .u = t.result[c].u[i] } };

                    /* As a pixel with 16-bit floating point numbers */
                    qcom_adreno_pack(0x62, SWAP_WZYX, false, v, half);
                    t.result[c].u[i] = lduw_le_p(half);
                }
                set_half_reg(w, dst + c, &t.result[c]);
            } else {
                set_reg(w, dst + c, &t.result[c]);
            }
        }
    }
}

static void setup_pixels(AdrenoDraw *d)
{
    Ir3Wave *w = &d->wave;
    Ir3Vec v;

    for (int n = 0; n < 2; n++) {
        for (int i = 0; i < 2; i++) {
            /* For the pixel, centroid, and sample: they are the same here */
            unsigned regs[] = {
                extract32(d->prog_id[1], n * 8, 8),
                extract32(d->prog_id[1], 16 + n * 8, 8),
                extract32(d->prog_id[2], n * 8, 8),
            };

            for (int k = 0; k < ARRAY_SIZE(regs); k++) {
                if (regs[k] < REG_NONE) {
                    w->r[regs[k] + i] = d->ij[n][i];
                }
            }
        }
    }
    if (extract32(d->prog_id[0], 0, 8) < REG_NONE) {
        FOR_LANES(i) {
            v.u[i] = d->front[i / 4] ? 0 : UINT32_MAX;
        }
        set_half_reg(w, extract32(d->prog_id[0], 0, 8), &v);
    }
    if (extract32(d->prog_id[0], 16, 8) < REG_NONE) {
        FOR_LANES(i) {
            v.u[i] = d->coverage[i];
        }
        set_reg(w, extract32(d->prog_id[0], 16, 8), &v);
    }
    set_reg(w, extract32(d->prog_id[0], 24, 8), &d->w);
    if (extract32(d->prog_id[2], 16, 8) < REG_NONE) {
        unsigned reg = extract32(d->prog_id[2], 16, 8);

        /* Centers of pixels, in units of 1/16 */
        FOR_LANES(i) {
            uint32_t pos = d->quad_pos[i / 4];

            w->r[reg].u[i] = ((pos & 0xffff) + (i & 1)) * 16 + 8;
            w->r[reg + 1].u[i] = ((pos >> 16) + (i >> 1 & 1)) * 16 + 8;
        }
    }
    if (extract32(d->prog_id[2], 24, 8) < REG_NONE) {
        unsigned reg = extract32(d->prog_id[2], 24, 8);

        w->r[reg] = d->z;
        w->r[reg + 1] = d->w;
    }
}

static void flush_quads(AdrenoDraw *d)
{
    Ir3Wave *w = &d->wave;
    uint32_t output = d->regs[REG_SP_PS_OUTPUT_CNTL];

    d->num_clipped = 0;
    if (!d->num_quads) {
        return;
    }
    for (int i = d->num_quads * 4; i < LANES; i++) {
        d->coverage[i] = 0;
    }
    for (int i = d->num_quads; i < NUM_QUADS; i++) {
        d->quad_pos[i] = 0;
        w->vertex[i][0] = NULL;
    }
    FOR_LANES(i) {
        w->live[i] = i < d->num_quads * 4 ? UINT32_MAX : 0;
        w->killed[i] = 0;
    }
    if (d->fs) {
        setup_pixels(d);
        prefetch_textures(d);
        qcom_adreno_ir3_run(d->g, d->fs, w);
        FOR_LANES(i) {
            d->coverage[i] = w->killed[i] ? 0 : d->coverage[i];
        }
    }
    if (d->late_test) {
        uint32_t values[LANES];
        bool has_ref = false;

        if (extract32(output, 16, 8) < REG_NONE) {
            qcom_adreno_ir3_get_uint(w, extract32(output, 16, 8), false,
                                     values);
            FOR_LANES(i) {
                d->coverage[i] &= values[i];
            }
        }
        if (d->to_coverage) {
            qcom_adreno_ir3_get_float(w, d->target[0].reg + 3,
                                      d->target[0].half, (float *)values);
            FOR_LANES(i) {
                float a = ((float *)values)[i];
                unsigned n = !(a > 0) ? 0 : a >= 1 ? d->samples :
                             a * d->samples + 0.5f;

                d->coverage[i] &= MAKE_64BIT_MASK(0, n ?: 1) & -(n > 0);
            }
        }
        if (extract32(output, 8, 8) < REG_NONE) {
            qcom_adreno_ir3_get_float(w, extract32(output, 8, 8), false,
                                      d->z.f);
            memset(d->sample_dz, 0, sizeof(d->sample_dz));
        }
        if (extract32(output, 24, 8) < REG_NONE) {
            qcom_adreno_ir3_get_uint(w, extract32(output, 24, 8), false,
                                     values);
            has_ref = true;
        }
        for (int quad = 0; quad < d->num_quads; quad++) {
            if (d->test) {
                test_quad(d, quad, has_ref ? values : NULL);
            }
            count_samples(d, quad);
        }
    }
    for (int n = 0; n < d->num_targets; n++) {
        if (d->target[n].write) {
            write_target(d, n);
        }
    }
    d->num_quads = 0;
}

/* Triangles */

typedef struct Edge {
    int64_t dx, dy;             /* change for a pixel */
    int64_t c;                  /* value at the origin of the first pixel */
    int64_t sample[MAX_SAMPLES];
    int64_t lowest, highest;    /* differences in a block */
} Edge;

#define BLOCK                   8

static void init_edge(const AdrenoDraw *d, Edge *e, const int64_t *a,
                      const int64_t *b, int64_t ox, int64_t oy, int sign)
{
    int64_t dx = (b[0] - a[0]) * sign, dy = (b[1] - a[1]) * sign;
    /* Pixels on the edge are inside if it is at the top or left */
    bool inside = dy < 0 || (dy == 0 && dx > 0);

    e->c = dx * (oy - a[1]) - dy * (ox - a[0]) - !inside;
    e->dx = -dy * SUBPIXELS;
    e->dy = dx * SUBPIXELS;
    e->lowest = INT64_MAX;
    e->highest = INT64_MIN;
    for (int s = 0; s < d->samples; s++) {
        e->sample[s] = dx * d->sample_y[s] - dy * d->sample_x[s];
        e->lowest = MIN(e->lowest, e->sample[s]);
        e->highest = MAX(e->highest, e->sample[s]);
    }
    e->lowest += (MIN(e->dx, 0) + MIN(e->dy, 0)) * (BLOCK - 1);
    e->highest += (MAX(e->dx, 0) + MAX(e->dy, 0)) * (BLOCK - 1);
}

typedef struct Triangle {
    Edge edge[3];
    /* Functions of the position relative to the first pixel */
    double weight[2][3];        /* of the vertices 1 and 2 */
    double z[3];
    float w[3];
    const uint32_t *vpc[4];
    bool front;
    bool affine;
} Triangle;

static void add_quad(AdrenoDraw *d, const Triangle *t, int x, int y, int rx,
                     int ry, const uint8_t *cov)
{
    uint32_t pos = (uint32_t)y << 16 | x;
    unsigned quad;

    if (d->fs || d->late_test) {
        /* Pixels of a wave must not depend on each other */
        for (int i = 0; i < d->num_quads; i++) {
            if (d->quad_pos[i] == pos) {
                flush_quads(d);
                break;
            }
        }
    }
    quad = d->num_quads;
    d->quad_pos[quad] = pos;
    d->front[quad] = t->front;
    memcpy(&d->coverage[quad * 4], cov, 4);
    for (int i = 0; i < 4; i++) {
        double px = rx + (i & 1) + 0.5, py = ry + (i >> 1) + 0.5;
        double z = t->z[0] + t->z[1] * px + t->z[2] * py;

        d->z.f[quad * 4 + i] = z;
    }
    for (int s = 0; s < d->samples; s++) {
        d->sample_dz[quad][s] =
            d->samples == 1 ? 0 :
            t->z[1] * (d->sample_x[s] / 256.0 - 0.5) +
            t->z[2] * (d->sample_y[s] / 256.0 - 0.5);
    }
    if (!d->late_test) {
        if (d->test && !test_quad(d, quad, NULL)) {
            return;
        }
        count_samples(d, quad);
        if (!d->fs) {
            return;
        }
    }
    for (int i = 0; i < 4; i++) {
        double px = rx + (i & 1) + 0.5, py = ry + (i >> 1) + 0.5;
        unsigned lane = quad * 4 + i;
        float b1 = t->weight[0][0] + t->weight[0][1] * px +
                   t->weight[0][2] * py;
        float b2 = t->weight[1][0] + t->weight[1][1] * px +
                   t->weight[1][2] * py;
        float w = t->w[0] + (t->w[1] - t->w[0]) * b1 +
                  (t->w[2] - t->w[0]) * b2;

        d->ij[1][0].f[lane] = b1;
        d->ij[1][1].f[lane] = b2;
        d->w.f[lane] = w;
        if (t->affine) {
            d->ij[0][0].f[lane] = b1;
            d->ij[0][1].f[lane] = b2;
        } else {
            d->ij[0][0].f[lane] = b1 * t->w[1] / w;
            d->ij[0][1].f[lane] = b2 * t->w[2] / w;
        }
    }
    memcpy(d->wave.vertex[quad], t->vpc, sizeof(t->vpc));
    if (++d->num_quads == NUM_QUADS) {
        flush_quads(d);
    }
}

static void draw_block(AdrenoDraw *d, const Triangle *t, Rect r, int bx,
                       int by, int x0, int y0)
{
    int64_t c[3];
    bool all = bx >= r.x0 && by >= r.y0 && bx + BLOCK <= r.x1 &&
               by + BLOCK <= r.y1;

    for (int k = 0; k < 3; k++) {
        const Edge *e = &t->edge[k];

        c[k] = e->c + e->dx * (bx - x0) + e->dy * (by - y0);
        if (c[k] + e->highest < 0) {
            return;
        }
        all = all && c[k] + e->lowest >= 0;
    }
    for (int y = 0; y < BLOCK; y += 2) {
        for (int x = 0; x < BLOCK; x += 2) {
            uint8_t cov[4] = { 0 };

            if (all) {
                memset(cov, d->sample_mask, 4);
            } else {
                for (int i = 0; i < 4; i++) {
                    int px = x + (i & 1), py = y + (i >> 1);
                    uint32_t outside = 0;

                    if (bx + px < r.x0 || bx + px >= r.x1 ||
                        by + py < r.y0 || by + py >= r.y1) {
                        continue;
                    }
                    for (int k = 0; k < 3; k++) {
                        const Edge *e = &t->edge[k];
                        int64_t v = c[k] + e->dx * px + e->dy * py;

                        for (int s = 0; s < d->samples; s++) {
                            outside |= (uint32_t)(v + e->sample[s] < 0) << s;
                        }
                    }
                    cov[i] = ~outside & d->sample_mask;
                }
            }
            if (cov[0] | cov[1] | cov[2] | cov[3]) {
                add_quad(d, t, bx + x, by + y, bx + x - x0, by + y - y0, cov);
            }
        }
    }
}

/* @flat: the vertex whose values are for the whole triangle */
static void draw_triangle(AdrenoDraw *d, const Vertex *v, const uint32_t *flat,
                          int facing)
{
    int64_t p[3][2], area;
    Rect r = d->scissor;
    Triangle t;
    double inverse;
    int sign, x0, y0;

    for (int i = 0; i < 3; i++) {
        /* Also false for NaN. The edges must fit into 64 bits. */
        if (!(fabsf(v[i].x) < 1e6f && fabsf(v[i].y) < 1e6f)) {
            return;
        }
        p[i][0] = lrintf(v[i].x * SUBPIXELS);
        p[i][1] = lrintf(v[i].y * SUBPIXELS);
    }
    area = (p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) -
           (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]);
    if (!area) {
        return;
    }
    if (facing < 0) {
        /* Positive is clockwise on the screen */
        t.front = (area > 0) == !!(d->su_cntl & BIT(2));
        if (d->su_cntl & (t.front ? BIT(0) : BIT(1))) {
            return;
        }
    } else {
        t.front = facing;
    }
    r = intersect(r, (Rect) {
        MIN(MIN(p[0][0], p[1][0]), p[2][0]) >> 8,
        MIN(MIN(p[0][1], p[1][1]), p[2][1]) >> 8,
        (MAX(MAX(p[0][0], p[1][0]), p[2][0]) >> 8) + 1,
        (MAX(MAX(p[0][1], p[1][1]), p[2][1]) >> 8) + 1,
    });
    if (r.x0 >= r.x1 || r.y0 >= r.y1) {
        return;
    }
    x0 = QEMU_ALIGN_DOWN(r.x0, BLOCK);
    y0 = QEMU_ALIGN_DOWN(r.y0, BLOCK);

    sign = area > 0 ? 1 : -1;
    for (int k = 0; k < 3; k++) {
        /* The edge is opposite of vertex K */
        init_edge(d, &t.edge[k], p[(k + 1) % 3], p[(k + 2) % 3],
                  (int64_t)x0 * SUBPIXELS, (int64_t)y0 * SUBPIXELS, sign);
    }
    inverse = 1.0 / llabs(area);
    for (int n = 0; n < 2; n++) {
        const int64_t *a = p[(n + 2) % 3], *b = p[n];
        int64_t dx = (b[0] - a[0]) * sign, dy = (b[1] - a[1]) * sign;
        double ox = (double)x0 * SUBPIXELS - a[0];
        double oy = (double)y0 * SUBPIXELS - a[1];

        t.weight[n][0] = (dx * oy - dy * ox) * inverse;
        t.weight[n][1] = -dy * (double)SUBPIXELS * inverse;
        t.weight[n][2] = dx * (double)SUBPIXELS * inverse;
    }
    for (int i = 0; i < 3; i++) {
        t.z[i] = (i ? 0 : v[0].z) +
                 t.weight[0][i] * ((double)v[1].z - v[0].z) +
                 t.weight[1][i] * ((double)v[2].z - v[0].z);
        t.w[i] = v[i].w;
        t.vpc[i + 1] = v[i].vpc;
    }
    t.vpc[0] = flat;
    t.affine = v[0].w == v[1].w && v[0].w == v[2].w;
    if (d->su_cntl & BIT(11)) {
        float scale, offset, clamp;
        AdrenoValue value[3];
        double bias;

        for (int i = 0; i < 3; i++) {
            value[i].u = d->regs[REG_GRAS_SU_POLY_OFFSET + i];
        }
        scale = value[0].f;
        offset = value[1].f;
        clamp = value[2].f;
        bias = MAX(fabs(t.z[1]), fabs(t.z[2])) * scale +
               offset * (d->depth_format == DEPTH_16 ? 0x1p-16 : 0x1p-24);
        if (clamp > 0) {
            bias = MIN(bias, clamp);
        } else if (clamp < 0) {
            bias = MAX(bias, clamp);
        }
        t.z[0] += bias;
    }
    for (int y = y0; y < r.y1; y += BLOCK) {
        for (int x = x0; x < r.x1; x += BLOCK) {
            draw_block(d, &t, r, x, y, x0, y0);
        }
    }
}

/* From the coordinates of the shader to the ones of the screen */
static void transform(const AdrenoDraw *d, const uint32_t *vpc, Vertex *v)
{
    const float *pos = (const float *)&vpc[d->position];
    float w = d->cl_cntl & BIT(9) ? 1 : 1 / pos[3];

    v->x = pos[0] * w;
    v->y = pos[1] * w;
    v->z = pos[2] * w;
    v->w = d->cl_cntl & BIT(9) ? pos[3] : w;
    v->vpc = vpc;
    if (d->swap_axes) {
        float x = v->x;

        v->x = v->y;
        v->y = x;
    }
    if (!(d->cl_cntl & BIT(8))) {
        v->x = v->x * d->viewport[1] + d->viewport[0];
        v->y = v->y * d->viewport[3] + d->viewport[2];
        v->z = v->z * d->viewport[5] + d->viewport[4];
    }
}

/* Signed distance of a vertex from a plane at which to clip */
static float clip_distance(const AdrenoDraw *d, const uint32_t *vpc, int plane)
{
    const float *pos = (const float *)&vpc[d->position];

    switch (plane) {
    case 0:
        return pos[3] - 1e-6f;
    case 1:
        return pos[2];
    default:
        return pos[3] - pos[2];
    }
}

static void assemble_triangle(AdrenoDraw *d, const uint32_t *a,
                              const uint32_t *b, const uint32_t *c,
                              const uint32_t *flat)
{
    const uint32_t *in[8] = { a, b, c }, *out[8];
    unsigned num = 3;
    Vertex v[8];

    if (!(d->cl_cntl & (BIT(0) | BIT(9)))) {
        /* A triangle gets up to one more vertex from each plane */
        if (d->num_clipped + 6 > MAX_CLIPPED) {
            flush_quads(d);
        }
        for (int plane = 0; plane < 3; plane++) {
            float dist[8];
            unsigned n = 0, outside = 0;

            if (d->cl_cntl & BIT(plane) && plane) {
                continue;
            }
            for (int i = 0; i < num; i++) {
                dist[i] = clip_distance(d, in[i], plane);
                outside += !(dist[i] >= 0);
            }
            if (!outside) {
                continue;
            }
            if (outside == num) {
                return;
            }
            for (int i = 0; i < num; i++) {
                int next = (i + 1) % num;

                if (dist[i] >= 0) {
                    out[n++] = in[i];
                }
                if ((dist[i] >= 0) != (dist[next] >= 0)) {
                    float *new = (float *)d->clipped[d->num_clipped++];
                    const float *p = (const float *)in[i];
                    const float *q = (const float *)in[next];
                    float f = dist[i] / (dist[i] - dist[next]);

                    for (int k = 0; k < d->stride; k++) {
                        new[k] = p[k] + (q[k] - p[k]) * f;
                    }
                    out[n++] = (uint32_t *)new;
                }
            }
            num = n;
            memcpy(in, out, sizeof(in));
        }
    }
    for (int i = 0; i < num; i++) {
        transform(d, in[i], &v[i]);
    }
    for (int i = 2; i < num; i++) {
        Vertex t[3] = { v[0], v[i - 1], v[i] };

        draw_triangle(d, t, flat, -1);
    }
}

/* Two triangles */
static void draw_rectangle(AdrenoDraw *d, const Vertex v[4],
                           const uint32_t *flat)
{
    Vertex t[3] = { v[0], v[1], v[2] };

    draw_triangle(d, t, flat, 1);
    t[0] = v[2];
    t[1] = v[1];
    t[2] = v[3];
    draw_triangle(d, t, flat, 1);
}

static void assemble_line(AdrenoDraw *d, const uint32_t *a, const uint32_t *b,
                          const uint32_t *flat)
{
    float half = extract32(d->su_cntl, 3, 8) / 4.0f;
    Vertex v[4];
    float dx, dy, length;

    if (clip_distance(d, a, 0) < 0 || clip_distance(d, b, 0) < 0) {
        return;
    }
    transform(d, a, &v[0]);
    transform(d, b, &v[2]);
    dx = v[2].x - v[0].x;
    dy = v[2].y - v[0].y;
    length = sqrtf(dx * dx + dy * dy);
    if (!(length > 0)) {
        return;
    }
    half = MAX(half, 0.5f);
    dx *= half / length;
    dy *= half / length;
    v[1] = v[0];
    v[3] = v[2];
    v[0].x += dy;
    v[0].y -= dx;
    v[1].x -= dy;
    v[1].y += dx;
    v[2].x += dy;
    v[2].y -= dx;
    v[3].x -= dy;
    v[3].y += dx;
    draw_rectangle(d, v, flat);
}

static void assemble_point(AdrenoDraw *d, const uint32_t *a)
{
    float size = extract32(d->regs[REG_GRAS_SU_POINT_SIZE], 0, 16) / 16.0f;
    float min = extract32(d->regs[REG_GRAS_SU_POINT_MINMAX], 0, 16) / 16.0f;
    float max = extract32(d->regs[REG_GRAS_SU_POINT_MINMAX], 16, 16) / 16.0f;
    Vertex v[4];

    if (clip_distance(d, a, 0) < 0) {
        return;
    }
    transform(d, a, &v[0]);
    if (d->point_size >= 0) {
        size = ((const float *)a)[d->point_size];
    }
    size = MAX(MIN(size, max), min) / 2;
    /*
     * One triangle around the point, with a scissor. The weights of its
     * vertices 1 and 2 are half of the coordinates on the point.
     */
    v[1] = v[2] = v[0];
    v[0].x -= size;
    v[0].y -= size;
    v[1].x += size * 3;
    v[1].y -= size;
    v[2].x -= size;
    v[2].y += size * 3;
    {
        Rect scissor = d->scissor;

        d->scissor = intersect(scissor, (Rect) {
            ceilf(v[0].x - 0.5f), ceilf(v[0].y - 0.5f),
            ceilf(v[0].x + size * 2 - 0.5f), ceilf(v[0].y + size * 2 - 0.5f),
        });
        draw_triangle(d, v, a, 1);
        d->scissor = scissor;
    }
}

static void assemble(AdrenoDraw *d, unsigned prim, const uint32_t *vpc,
                     const uint32_t *index, uint32_t count, bool restart)
{
    bool last = d->regs[REG_PC_CNTL] & BIT(1);
    const uint32_t *v[3];
    uint32_t n = 0;             /* since the start of the strip */

#define VPC(i)                  (vpc + (size_t)index[i] * d->stride)

    for (uint32_t i = 0; i < count; i++) {
        if (restart && index[i] == UINT32_MAX) {
            n = 0;
            continue;
        }
        switch (prim) {
        case PRIM_POINTLIST:
            assemble_point(d, VPC(i));
            break;
        case PRIM_LINELIST:
        case PRIM_LINESTRIP:
        case PRIM_LINELOOP:
            v[n ? 1 : 0] = VPC(i);
            if (n) {
                assemble_line(d, v[0], v[1], v[last]);
                v[0] = v[1];
                if (prim == PRIM_LINELIST) {
                    n = 0;
                    continue;
                }
            }
            n++;
            break;
        case PRIM_TRILIST:
        case PRIM_RECTLIST:
            v[n++] = VPC(i);
            if (n == 3) {
                assemble_triangle(d, v[0], v[1], v[2], v[last ? 2 : 0]);
                if (prim == PRIM_RECTLIST && d->num_clipped < MAX_CLIPPED) {
                    /* The fourth corner is opposite of the second one */
                    float *new = (float *)d->clipped[d->num_clipped++];

                    for (int k = 0; k < d->stride; k++) {
                        new[k] = ((const float *)v[0])[k] +
                                 ((const float *)v[2])[k] -
                                 ((const float *)v[1])[k];
                    }
                    assemble_triangle(d, v[0], v[2], (uint32_t *)new,
                                      v[last ? 2 : 0]);
                    flush_quads(d);
                }
                n = 0;
            }
            break;
        case PRIM_TRIFAN:
            if (n < 2) {
                v[n++] = VPC(i);
                break;
            }
            v[2] = VPC(i);
            assemble_triangle(d, v[0], v[1], v[2], v[last ? 2 : 1]);
            v[1] = v[2];
            break;
        case PRIM_TRISTRIP:
            if (n < 2) {
                v[n++] = VPC(i);
                break;
            }
            v[2] = VPC(i);
            if (n & 1) {
                assemble_triangle(d, v[1], v[0], v[2], v[last ? 2 : 0]);
            } else {
                assemble_triangle(d, v[0], v[1], v[2], v[last ? 2 : 0]);
            }
            v[0] = v[1];
            v[1] = v[2];
            n++;
            break;
        }
    }
}

/* Vertices */

static void fetch_attribute(AdrenoDraw *d, const Attribute *a, Ir3Wave *w,
                            const uint32_t *vertex, const uint32_t *instance,
                            unsigned count)
{
    unsigned cpp = qcom_adreno_formats[a->format].cpp;
    uint64_t last = UINT64_MAX;
    AdrenoValue v[4];

    for (int i = 0; i < count; i++) {
        uint32_t n = a->instanced ?
            d->regs[REG_VFD_INSTANCE_START] + instance[i] / MAX(a->step, 1) :
            vertex[i];
        uint64_t offset = (uint64_t)n * a->stride + a->offset;

        if (offset != last) {
            uint8_t data[16] = { 0 };

            if (offset + cpp <= a->size) {
                qcom_adreno_read(d->g, a->base + offset, data, cpp);
            }
            qcom_adreno_unpack(a->format, a->swap, false, data, v);
            last = offset;
        }
        for (int c = 0; c < 4; c++) {
            if (a->mask & BIT(c)) {
                w->r[(a->reg + c) & 0xff].u[i] = v[c].u;
            }
        }
    }
}

/* Run the vertex shader, and collect its results in the VPC */
static void shade_vertices(AdrenoDraw *d, const uint32_t *vertex,
                           const uint32_t *instance, uint32_t count,
                           uint32_t *vpc)
{
    uint32_t regs = d->regs[REG_VFD_CNTL_1];
    /* The wave for pixels can not be in use yet */
    Ir3Wave *w = &d->wave;

    w->stage = STAGE_VS;
    w->consts = d->g->consts[STAGE_VS];
    memset(w->vertex, 0, sizeof(w->vertex));
    for (uint32_t first = 0; first < count; first += LANES) {
        unsigned n = MIN(count - first, LANES);

        FOR_LANES(i) {
            w->live[i] = i < n ? UINT32_MAX : 0;
            w->killed[i] = 0;
        }
        for (int i = 0; i < n; i++) {
            w->r[extract32(regs, 0, 8)].u[i] = vertex[first + i];
            w->r[extract32(regs, 8, 8)].u[i] =
                d->regs[REG_VFD_INSTANCE_START] + instance[first + i];
        }
        for (int i = 0; i < d->num_attributes; i++) {
            fetch_attribute(d, &d->attribute[i], w, vertex + first,
                            instance + first, n);
        }
        qcom_adreno_ir3_run(d->g, d->vs, w);
        for (int k = 0; k < d->num_outputs; k++) {
            const Output *o = &d->output[k];

            for (int c = 0; c < 4; c++) {
                const uint32_t *r = w->r[(o->reg + c) & 0xff].u;

                if (!(o->mask & BIT(c)) || o->loc + c >= d->stride) {
                    continue;
                }
                for (int i = 0; i < n; i++) {
                    vpc[(size_t)(first + i) * d->stride + o->loc + c] = r[i];
                }
            }
        }
    }
}

static void setup_vertices(AdrenoDraw *d)
{
    const uint32_t *r = d->regs;
    uint32_t cntl = r[REG_VPC_VS_CNTL];

    d->vs = qcom_adreno_ir3_get(d->g, adreno_reg64(d->g, REG_SP_VS_BASE),
                                r[REG_SP_VS_INSTR_SIZE] * 16);
    d->num_attributes = MIN(extract32(r[REG_VFD_CNTL_0], 8, 6),
                            MAX_ATTRIBUTES);
    for (int i = 0; i < d->num_attributes; i++) {
        Attribute *a = &d->attribute[i];
        uint32_t instr = r[REG_VFD_FETCH_INSTR + i * 2];
        uint32_t buffer = REG_VFD_VERTEX_BUFFER + extract32(instr, 0, 5) * 4;

        a->base = adreno_reg64(d->g, buffer);
        a->size = r[buffer + 2];
        a->stride = r[buffer + 3];
        a->offset = extract32(instr, 5, 12);
        a->instanced = extract32(instr, 17, 1);
        a->format = extract32(instr, 20, 8);
        a->swap = extract32(instr, 28, 2);
        a->step = r[REG_VFD_FETCH_INSTR + i * 2 + 1];
        a->mask = extract32(r[REG_VFD_DEST_CNTL + i], 0, 4);
        a->reg = extract32(r[REG_VFD_DEST_CNTL + i], 4, 8);
        if (!qcom_adreno_formats[a->format].type) {
            qemu_log_mask(LOG_UNIMP, "qcom-adreno: vertices with format "
                          "0x%02x\n", a->format);
        }
    }
    d->position = extract32(cntl, 8, 8);
    d->stride = d->position + 4;
    d->num_outputs = MIN(extract32(r[REG_SP_VS_OUTPUT_CNTL], 0, 6),
                         MAX_OUTPUTS);
    for (int i = 0; i < d->num_outputs; i++) {
        uint32_t out = r[REG_SP_VS_OUTPUT + i / 2] >> (i % 2 * 16);
        Output *o = &d->output[i];

        o->reg = extract32(out, 0, 8);
        o->mask = extract32(out, 8, 4);
        o->loc = extract32(r[REG_SP_VS_VPC_DEST + i / 4], i % 4 * 8, 8);
        d->stride = MAX(d->stride, o->loc + 4);
    }
    d->stride = MIN(d->stride, VPC_SIZE + 4);
    d->position = MIN(d->position, VPC_SIZE);
    d->point_size = extract32(cntl, 16, 8);
    if (d->point_size >= d->stride) {
        d->point_size = -1;
    }
}

static void setup_samples(AdrenoDraw *d)
{
    static const uint8_t positions[4][MAX_SAMPLES][2] = {
        { { 8, 8 } },
        { { 12, 12 }, { 4, 4 } },
        { { 6, 2 }, { 14, 6 }, { 2, 10 }, { 10, 14 } },
        { { 9, 5 }, { 7, 11 }, { 13, 9 }, { 5, 3 },
          { 3, 13 }, { 1, 7 }, { 11, 15 }, { 15, 1 } },
    };
    const uint32_t *r = &d->regs[REG_GRAS_SC_MSAA_SAMPLE_POS];
    unsigned msaa = extract32(d->regs[REG_RB_RAS_MSAA_CNTL], 0, 2);

    d->samples = 1 << msaa;
    d->sample_mask = extract32(d->regs[REG_RB_BLEND_CNTL], 16, 16) &
                     ((1 << d->samples) - 1);
    for (int i = 0; i < d->samples; i++) {
        unsigned x = positions[msaa][i][0], y = positions[msaa][i][1];

        if (r[0] & BIT(1) && i < 4) {
            x = extract32(r[1], i * 8, 4);
            y = extract32(r[1], i * 8 + 4, 4);
        }
        d->sample_x[i] = x * (SUBPIXELS / 16);
        d->sample_y[i] = y * (SUBPIXELS / 16);
    }
}

/* Targets in GMEM have the size of a bin */
static void setup_surface(AdrenoDraw *d, AdrenoSurface *s, uint32_t gmem_base,
                          uint64_t base, uint32_t pitch, unsigned mode,
                          unsigned format)
{
    uint32_t cntl = d->regs[REG_RB_CNTL];

    if (extract32(cntl, 22, 2) == BUFFERS_IN_GMEM) {
        mode = TILE6_2;
        base = gmem_base;
        pitch = (extract32(cntl, 0, 6) << 5) *
                qcom_adreno_formats[format].cpp * d->samples;
    }
    qcom_adreno_surface_init(d->g, s, base, pitch, mode, format, d->samples);
}

static void setup_depth(AdrenoDraw *d)
{
    static const uint8_t formats[8] = {
        [DEPTH_16] = FMT6_16_UNORM,
        [DEPTH_24_8] = FMT6_Z24_UNORM_S8_UINT,
        [DEPTH_32] = FMT6_32_FLOAT,
    };
    const uint32_t *r = d->regs;

    d->depth_cntl = r[REG_RB_DEPTH_CNTL];
    d->stencil_cntl = r[REG_RB_STENCIL_CNTL];
    d->depth_format = extract32(r[REG_RB_DEPTH_BUFFER_INFO], 0, 3);
    d->separate_stencil = r[REG_RB_STENCIL_BUFFER_INFO] & 1;
    if (!formats[d->depth_format]) {
        d->depth_format = DEPTH_NONE;
    }
    if (d->depth_format) {
        setup_surface(d, &d->depth, r[REG_RB_DEPTH_GMEM_BASE],
                      adreno_reg64(d->g, REG_RB_DEPTH_BUFFER_BASE),
                      r[REG_RB_DEPTH_BUFFER_PITCH] << 6, TILE6_3,
                      formats[d->depth_format]);
    } else {
        d->depth_cntl = 0;
    }
    if (d->separate_stencil) {
        setup_surface(d, &d->stencil, r[REG_RB_STENCIL_GMEM_BASE],
                      adreno_reg64(d->g, REG_RB_STENCIL_BUFFER_BASE),
                      r[REG_RB_STENCIL_BUFFER_PITCH] << 6, TILE6_3,
                      FMT6_8_UINT);
    } else if (d->depth_format != DEPTH_24_8) {
        d->stencil_cntl = 0;
    }
    d->test = d->depth_cntl & (BIT(0) | BIT(7)) || d->stencil_cntl & BIT(0);
    for (int i = 0; i < 2; i++) {
        AdrenoValue v = { .u = r[REG_RB_DEPTH_BOUND_MIN + i] };

        d->depth_bounds[i] = v.f;
    }
}

static void setup_pixel_state(AdrenoDraw *d)
{
    static const uint8_t swaps[4][4] = {
        [SWAP_WZYX] = { 0, 8, 16, 24 },
        [SWAP_WXYZ] = { 16, 8, 0, 24 },
        [SWAP_ZYXW] = { 8, 16, 24, 0 },
        [SWAP_XYZW] = { 24, 16, 8, 0 },
    };
    const uint32_t *r = d->regs;
    uint32_t output = r[REG_SP_PS_OUTPUT_CNTL];
    uint32_t control = r[REG_RB_BLEND_CNTL];
    bool any = false;

    d->num_targets = MIN(extract32(r[REG_RB_PS_MRT_CNTL], 0, 4), MAX_TARGETS);
    for (int i = 0; i < d->num_targets; i++) {
        Target *t = &d->target[i];
        const uint32_t *mrt = &r[REG_RB_MRT + i * 8];
        uint32_t info = mrt[2];
        const AdrenoFormat *f;

        t->format = extract32(info, 0, 8);
        t->swap = extract32(info, 13, 2);
        t->srgb = extract32(r[REG_RB_SRGB_CNTL], i, 1);
        t->reg = extract32(r[REG_SP_PS_OUTPUT + i], 0, 8);
        t->half = extract32(r[REG_SP_PS_OUTPUT + i], 8, 1);
        t->write = extract32(mrt[0], 7, 4) &
                   extract32(r[REG_RB_PS_OUTPUT_MASK], i * 4, 4);
        t->blend = extract32(mrt[0], 0, 1);
        t->blend_alpha = extract32(mrt[0], 1, 1);
        t->blend_control = mrt[1];
        t->is_int = adreno_format_is_int(t->format);
        t->is_rgba8 = t->format == FMT6_8_8_8_8_UNORM && !t->srgb;
        f = &qcom_adreno_formats[t->format];
        if (!f->type && t->write) {
            qemu_log_mask(LOG_UNIMP, "qcom-adreno: target with format 0x%02x\n",
                          t->format);
        }
        if (extract32(mrt[0], 2, 1)) {
            qemu_log_mask(LOG_UNIMP, "qcom-adreno: logic operation\n");
        }
        if (!f->type || t->reg >= REG_NONE) {
            t->write = 0;
            continue;
        }
        t->write_bits = 0;
        for (int c = 0; c < 4; c++) {
            t->shift[c] = swaps[t->swap][c];
            if (t->write & BIT(c)) {
                t->write_bits |= 0xffu << t->shift[c];
            }
        }
        setup_surface(d, &t->surface, mrt[7],
                      mrt[5] | (uint64_t)mrt[6] << 32, mrt[3] << 6,
                      extract32(info, 8, 2), t->format);
        any |= t->write;
    }
    for (int i = 0; i < 4; i++) {
        AdrenoValue v = { .u = r[REG_RB_BLEND_CONSTANT + i] };

        d->blend_constant[i] = v.f;
    }
    d->to_coverage = extract32(control, 10, 1) && d->num_targets;
    d->to_one = extract32(control, 11, 1);
    for (int i = 0; i < 3; i++) {
        d->prog_id[i] = r[REG_SP_REG_PROG_ID_0 + i];
    }

    d->fs = NULL;
    d->late_test = false;
    if (!(r[REG_RB_RENDER_CNTL] & BIT(7))) {
        bool changes = extract32(output, 8, 8) < REG_NONE ||
                       extract32(output, 16, 8) < REG_NONE ||
                       extract32(output, 24, 8) < REG_NONE || d->to_coverage;

        d->fs = qcom_adreno_ir3_get(d->g, adreno_reg64(d->g, REG_SP_PS_BASE),
                                    r[REG_SP_PS_INSTR_SIZE] * 16);
        d->late_test = changes || qcom_adreno_ir3_kills(d->fs);
        if (!any && !d->late_test) {
            d->fs = NULL;
        }
    }
    for (int i = 0; i < VPC_SIZE; i++) {
        unsigned shift = i % 16 * 2;
        unsigned mode = extract32(r[REG_VPC_VARYING_INTERP_MODE + i / 16],
                                  shift, 2);
        unsigned replace = extract32(r[REG_VPC_VARYING_REPLACE_MODE + i / 16],
                                     shift, 2);

        d->interp[i] = i < d->stride || mode > INTERP_FLAT ? mode :
                                                             INTERP_ZERO;
        if (replace >= 2 && r[REG_VPC_REPLACE_MODE_CNTL] & 1) {
            replace = 5 - replace;
        }
        d->point_interp[i] = replace ? INTERP_S + replace - 1 : d->interp[i];
    }
}

static void setup_triangles(AdrenoDraw *d)
{
    const uint32_t *r = d->regs;
    uint32_t cntl = r[REG_RB_CNTL], offset = r[REG_RB_WINDOW_OFFSET];
    unsigned rotation;

    d->cl_cntl = r[REG_GRAS_CL_CNTL];
    d->su_cntl = r[REG_GRAS_SU_CNTL];
    d->wave.half_no_inf = r[REG_SP_NC_MODE_CNTL_2] & BIT(3);
    /*
     * A panel can be mounted on its side, and the driver then has the hardware
     * turn the image. It does not flip the result, as it would need for images
     * which have their origin at the top: 270 degrees are only the exchange of
     * X and Y. This agrees with how shaders calculate the position of a pixel
     * in the original image. The viewport and everything after it have the
     * orientation of the panel.
     */
    rotation = extract32(r[REG_GRAS_SC_CNTL], 10, 2);
    d->swap_axes = rotation == 3;
    if (rotation && rotation != 3) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: rotation %u\n", rotation);
    }
    for (int i = 0; i < 6; i++) {
        AdrenoValue v = { .u = r[REG_GRAS_CL_VIEWPORT + i] };

        d->viewport[i] = v.f;
    }
    d->scissor = intersect(get_rect(&r[REG_GRAS_SC_SCREEN_SCISSOR]),
                           get_rect(&r[REG_GRAS_SC_VIEWPORT_SCISSOR]));
    d->scissor = intersect(d->scissor,
                           get_rect(&r[REG_GRAS_SC_WINDOW_SCISSOR]));
    d->offset_x = d->offset_y = 0;
    if (extract32(cntl, 22, 2) == BUFFERS_IN_GMEM) {
        d->offset_x = extract32(offset, 0, 14);
        d->offset_y = extract32(offset, 16, 14);
        d->scissor = intersect(d->scissor, (Rect) {
            d->offset_x, d->offset_y,
            d->offset_x + (extract32(cntl, 0, 6) << 5),
            d->offset_y + (extract32(cntl, 8, 7) << 4),
        });
    }
}

static void do_draw(AdrenoDraw *d, unsigned prim, const uint32_t *index,
                    uint32_t count, uint32_t instances, bool restart)
{
    QcomAdreno3d *g = d->g;
    uint32_t first = UINT32_MAX, last = 0, num, batch;
    g_autofree uint32_t *local = g_new(uint32_t, count);
    g_autofree uint32_t *vertex = NULL;
    g_autofree uint32_t *instance = NULL;
    bool range;

    for (uint32_t i = 0; i < count; i++) {
        if (!restart || index[i] != UINT32_MAX) {
            first = MIN(first, index[i]);
            last = MAX(last, index[i]);
        }
    }
    if (first > last) {
        return;
    }
    /* Shade each vertex once if the indices are close together */
    range = last - first < (uint64_t)count * 2 + LANES;
    num = range ? last - first + 1 : count;
    for (uint32_t i = 0; i < count; i++) {
        local[i] = restart && index[i] == UINT32_MAX ? UINT32_MAX :
                   range ? index[i] - first : i;
    }
    batch = MIN(MAX(VERTEX_BATCH / num, 1), instances);
    vertex = g_new(uint32_t, (size_t)num * batch);
    instance = g_new(uint32_t, (size_t)num * batch);
    if (g->vpc_size < (size_t)num * batch * d->stride) {
        g->vpc_size = (size_t)num * batch * d->stride;
        g->vpc = g_renew(uint32_t, g->vpc, g->vpc_size);
    }
    for (uint32_t start = 0; start < instances; start += batch) {
        uint32_t n = MIN(batch, instances - start);

        for (uint32_t i = 0; i < n; i++) {
            for (uint32_t k = 0; k < num; k++) {
                uint32_t v = range ? first + k :
                             restart && index[k] == UINT32_MAX ? 0 : index[k];

                vertex[i * num + k] = v + d->regs[REG_VFD_INDEX_OFFSET];
                instance[i * num + k] = start + i;
            }
        }
        shade_vertices(d, vertex, instance, num * n, g->vpc);

        d->wave.stage = STAGE_FS;
        d->wave.consts = g->consts[STAGE_FS];
        d->wave.swap_axes = d->regs[REG_TPL1_PS_ROTATION_CNTL] & 1;
        d->wave.interp = prim == PRIM_POINTLIST ? d->point_interp : d->interp;
        for (uint32_t i = 0; i < n; i++) {
            assemble(d, prim, g->vpc + (size_t)i * num * d->stride, local,
                     count, restart);
        }
        flush_quads(d);
    }
}

/* More would take too long, and is hardly intended */
#define MAX_INDICES             (4 * 1024 * 1024)

void qcom_adreno_draw(QcomAdreno3d *g, uint32_t initiator, uint32_t instances,
                      uint32_t count, uint32_t first, uint64_t index_base,
                      uint32_t max_indices)
{
    AdrenoDraw *d = g->draw;
    uint32_t *r = g->gpu->regs;
    unsigned prim = extract32(initiator, 0, 6);
    unsigned source = extract32(initiator, 6, 2);
    unsigned size = 1 << extract32(initiator, 10, 2);
    g_autofree uint32_t *index = NULL;
    bool restart = false;

    trace_qcom_adreno_draw(prim, count, instances, r[REG_RB_CNTL],
                           r[REG_RB_WINDOW_OFFSET]);
    if (extract32(r[REG_RB_CNTL], 18, 3) == BINNING_PASS || !count ||
        !instances) {
        return;
    }
    if (prim < PRIM_LINELIST || prim > PRIM_POINTLIST ||
        initiator & (BIT(16) | BIT(17)) || source == SOURCE_IMMEDIATE ||
        size > 4 || count > MAX_INDICES) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: draw with 0x%08x, %u indices\n",
                      initiator, count);
        return;
    }
    index = g_new(uint32_t, count);
    if (source == SOURCE_DMA) {
        uint32_t end = r[REG_PC_RESTART_INDEX];

        restart = r[REG_PC_CNTL] & BIT(0);
        for (uint32_t i = 0; i < count; i++) {
            uint64_t addr = index_base + ((uint64_t)first + i) * size;
            uint32_t v = 0;

            if ((uint64_t)first + i < max_indices) {
                const uint8_t *p = adreno_ptr(g, addr, false);

                v = size == 1 ? *p : size == 2 ? lduw_le_p(p) : ldl_le_p(p);
            }
            index[i] = restart && v == end ? UINT32_MAX : v;
        }
    } else {
        for (uint32_t i = 0; i < count; i++) {
            index[i] = i;
        }
    }

    d->g = g;
    d->regs = r;
    d->num_quads = 0;
    d->num_clipped = 0;
    setup_samples(d);
    setup_triangles(d);
    setup_vertices(d);
    setup_depth(d);
    setup_pixel_state(d);
    if (d->scissor.x0 >= d->scissor.x1 || d->scissor.y0 >= d->scissor.y1) {
        return;
    }
    do_draw(d, prim, index, count, instances, restart);
}

/* Copies */

static void average_samples(QcomAdreno3d *g, const AdrenoSurface *s,
                            unsigned format, unsigned swap, bool srgb, int x,
                            int y, AdrenoValue v[4])
{
    float sum[4] = { 0 };

    for (int i = 0; i < s->samples; i++) {
        qcom_adreno_unpack(format, swap, srgb,
                           adreno_pixel(g, s, x, y, i, false), v);
        for (int c = 0; c < 4; c++) {
            sum[c] += v[c].f;
        }
    }
    for (int c = 0; c < 4; c++) {
        v[c].f = sum[c] / s->samples;
    }
}

static bool is_depth(unsigned format)
{
    return format == FMT6_Z24_UNORM_S8_UINT ||
           format == FMT6_Z24_UINT_S8_UINT ||
           format == FMT6_Z24_UNORM_S8_UINT_AS_R8G8B8A8;
}

/* Copy between GMEM and memory, or fill GMEM */
void qcom_adreno_resolve(QcomAdreno3d *g)
{
    const uint32_t *r = g->gpu->regs;
    uint32_t info = r[REG_RB_RESOLVE_SYSTEM_INFO];
    uint32_t operation = r[REG_RB_RESOLVE_OPERATION];
    /* Software leaves it at 0 for some clears: assume the bin for drawing */
    uint32_t bin = r[REG_RB_RESOLVE_CNTL_3] ?: r[REG_RB_CNTL];
    uint32_t offset = r[REG_RB_RESOLVE_WINDOW_OFFSET];
    unsigned format = extract32(info, 7, 8), swap = extract32(info, 5, 2);
    unsigned type = extract32(operation, 0, 2);
    int width = extract32(bin, 0, 6) << 5, height = extract32(bin, 8, 7) << 4;
    int x0 = extract32(offset, 0, 14), y0 = extract32(offset, 16, 14);
    unsigned cpp = qcom_adreno_formats[format].cpp;
    Rect rect = intersect(get_rect(&r[REG_RB_RESOLVE_CNTL_1]),
                          (Rect) { x0, y0, x0 + width, y0 + height });
    AdrenoSurface gmem, memory;
    bool average;

    trace_qcom_adreno_resolve(type, format, rect.x0, rect.y0, rect.x1,
                              rect.y1, adreno_reg64(g,
                                                    REG_RB_RESOLVE_SYSTEM_BASE));
    if (!cpp) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: resolve with format 0x%02x\n",
                      format);
        return;
    }
    gmem.samples = 1 << extract32(r[REG_RB_RESOLVE_GMEM_INFO], 3, 2);
    qcom_adreno_surface_init(g, &gmem, r[REG_RB_RESOLVE_GMEM_BASE],
                             width * cpp * gmem.samples, TILE6_2, format,
                             gmem.samples);
    qcom_adreno_surface_init(g, &memory,
                             adreno_reg64(g, REG_RB_RESOLVE_SYSTEM_BASE),
                             r[REG_RB_RESOLVE_SYSTEM_PITCH] << 6,
                             extract32(info, 0, 2), format,
                             1 << extract32(info, 3, 2));
    average = gmem.samples > memory.samples && !(operation & BIT(2)) &&
              !is_depth(format) && !adreno_format_is_int(format);

    if (type == RESOLVE_LOAD) {
        for (int y = rect.y0; y < rect.y1; y++) {
            for (int x = rect.x0; x < rect.x1; x++) {
                for (int s = 0; s < gmem.samples; s++) {
                    memcpy(adreno_pixel(g, &gmem, x - x0, y - y0, s, true),
                           adreno_pixel(g, &memory, x, y,
                                        MIN(s, memory.samples - 1), false),
                           cpp);
                }
            }
        }
        return;
    }
    if (type == RESOLVE_STORE || type == RESOLVE_STORE_AND_CLEAR) {
        for (int y = rect.y0; y < rect.y1; y++) {
            for (int x = rect.x0; x < rect.x1; x++) {
                if (average) {
                    AdrenoValue v[4];

                    average_samples(g, &gmem, format, swap, false, x - x0,
                                    y - y0, v);
                    qcom_adreno_pack(format, swap, false, v,
                                     adreno_pixel(g, &memory, x, y, 0, true));
                    continue;
                }
                for (int s = 0; s < memory.samples; s++) {
                    memcpy(adreno_pixel(g, &memory, x, y, s, true),
                           adreno_pixel(g, &gmem, x - x0, y - y0,
                                        MIN(s, gmem.samples - 1), false),
                           cpp);
                }
            }
        }
    }
    if (type == RESOLVE_CLEAR || type == RESOLVE_STORE_AND_CLEAR) {
        uint32_t mask = extract32(operation, 4, 4);
        uint8_t value[16], write[16];

        for (int i = 0; i < 4; i++) {
            stl_le_p(value + i * 4, r[REG_RB_RESOLVE_CLEAR_COLOR + i]);
        }
        memset(write, 0xff, sizeof(write));
        if (is_depth(format) && operation & BIT(3)) {
            /* Bits for the depth and the stencil value */
            memset(write, mask & 1 ? 0xff : 0, 3);
            write[3] = mask & 2 ? 0xff : 0;
        }
        for (int y = rect.y0 - y0; y < rect.y1 - y0; y++) {
            for (int x = rect.x0 - x0; x < rect.x1 - x0; x++) {
                for (int s = 0; s < gmem.samples; s++) {
                    uint8_t *p = adreno_pixel(g, &gmem, x, y, s, true);

                    for (int i = 0; i < cpp; i++) {
                        p[i] = (p[i] & ~write[i]) | (value[i] & write[i]);
                    }
                }
            }
        }
    }
}

/* Value for a fill, in a format which the copy engine has for itself */
static void get_clear_color(const uint32_t *r, unsigned ifmt,
                            AdrenoValue v[4])
{
    for (int c = 0; c < 4; c++) {
        uint32_t raw = r[REG_RB_A2D_CLEAR_COLOR + c];

        switch (ifmt) {
        case 0:         /* R2D_UNORM8 */
        case 1:         /* R2D_UNORM8_SRGB */
            v[c].f = (raw & 0xff) / 255.0f;
            break;
        case 2:         /* R2D_SNORM8 */
            v[c].f = MAX((int8_t)raw / 127.0f, -1.0f);
            break;
        case 3:         /* R2D_FLOAT16 */
            v[c].f = qcom_adreno_half_to_float(raw);
            break;
        default:
            v[c].u = raw;
            break;
        }
    }
}

/* Copy or fill a rectangle ("A2D") */
void qcom_adreno_blit(QcomAdreno3d *g)
{
    const uint32_t *r = g->gpu->regs;
    uint32_t cntl = r[REG_GRAS_A2D_BLT_CNTL];
    uint32_t dst_info = r[REG_RB_A2D_DEST_INFO];
    uint32_t src_info = r[REG_TPL1_A2D_SRC_INFO];
    unsigned format = extract32(dst_info, 0, 8);
    unsigned src_format = extract32(src_info, 0, 8);
    unsigned swap = extract32(dst_info, 10, 2);
    unsigned src_swap = extract32(src_info, 10, 2);
    bool srgb = extract32(dst_info, 13, 1);
    bool src_srgb = extract32(src_info, 13, 1);
    unsigned rotate = extract32(cntl, 0, 3), mask = extract32(cntl, 20, 4);
    unsigned cpp = qcom_adreno_formats[format].cpp;
    bool fill = extract32(cntl, 7, 1), linear = extract32(src_info, 16, 1);
    Rect full = get_rect(&r[REG_GRAS_A2D_DEST_TL]), rect = full;
    int sx0 = (int32_t)r[REG_GRAS_A2D_SRC_XMIN] >> 8;
    int sx1 = ((int32_t)r[REG_GRAS_A2D_SRC_XMIN + 1] >> 8) + 1;
    int sy0 = (int32_t)r[REG_GRAS_A2D_SRC_XMIN + 2] >> 8;
    int sy1 = ((int32_t)r[REG_GRAS_A2D_SRC_XMIN + 3] >> 8) + 1;
    int width = full.x1 - full.x0, height = full.y1 - full.y0;
    AdrenoSurface dst, src = { 0 };
    AdrenoValue color[4];
    float scale_x, scale_y;
    bool raw, scaled, partial;
    int src_w, src_h, ox = 0, oy = 0;

    if (extract32(cntl, 16, 1)) {
        rect = intersect(rect, get_rect(&r[REG_GRAS_A2D_SCISSOR_TL]));
    }
    trace_qcom_adreno_blit(fill, src_format, format, full.x0, full.y0, full.x1,
                           full.y1, adreno_reg64(g, REG_RB_A2D_DEST_BASE));
    if (!cpp || (!fill && !qcom_adreno_formats[src_format].cpp)) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: copy from format 0x%02x to "
                      "0x%02x\n", src_format, format);
        return;
    }
    qcom_adreno_surface_init(g, &dst, adreno_reg64(g, REG_RB_A2D_DEST_BASE),
                             r[REG_RB_A2D_DEST_PITCH] << 6,
                             extract32(dst_info, 8, 2), format,
                             1 << extract32(dst_info, 14, 2));
    /* The components of formats which have less are always written */
    partial = cpp == 4 && qcom_adreno_formats[format].width[0] == 8 &&
              mask != 0xf;
    if (fill) {
        get_clear_color(r, extract32(cntl, 24, 3), color);
    } else {
        uint32_t pitch = r[REG_TPL1_A2D_SRC_PITCH];

        qcom_adreno_surface_init(g, &src,
                                 adreno_reg64(g, REG_TPL1_A2D_SRC_BASE),
                                 extract32(pitch, 9, 15) << 6,
                                 extract32(src_info, 8, 2), src_format,
                                 1 << extract32(src_info, 14, 2));
        if (src.mode == TILE6_2) {
            uint32_t offset = r[REG_TPL1_WINDOW_OFFSET];

            ox = extract32(offset, 0, 14);
            oy = extract32(offset, 16, 14);
        }
    }
    src_w = sx1 - sx0;
    src_h = sy1 - sy0;
    if (rotate == 1 || rotate == 3) {
        scale_x = (float)src_w / height;
        scale_y = (float)src_h / width;
    } else {
        scale_x = (float)src_w / width;
        scale_y = (float)src_h / height;
    }
    scaled = scale_x != 1 || scale_y != 1;
    raw = !fill && !partial &&
          ((src_format == format && src_swap == swap && src_srgb == srgb) ||
           (is_depth(src_format) && is_depth(format))) &&
          !(linear && scaled) && (src.samples == 1 || is_depth(format));

    for (int y = rect.y0; y < rect.y1; y++) {
        for (int x = rect.x0; x < rect.x1; x++) {
            int dx = x - full.x0, dy = y - full.y0;
            int u = dx, v = dy, sx, sy;
            AdrenoValue value[4];
            uint8_t *p;

            switch (rotate) {
            case 1:
                u = dy;
                v = width - 1 - dx;
                break;
            case 2:
                u = width - 1 - dx;
                v = height - 1 - dy;
                break;
            case 3:
                u = height - 1 - dy;
                v = dx;
                break;
            case 4:
                u = width - 1 - dx;
                break;
            case 5:
                v = height - 1 - dy;
                break;
            }
            if (fill) {
                memcpy(value, color, sizeof(value));
            } else {
                float fx = (u + 0.5f) * scale_x, fy = (v + 0.5f) * scale_y;

                sx = (scaled ? (int)floorf(fx) : u) + sx0 - ox;
                sy = (scaled ? (int)floorf(fy) : v) + sy0 - oy;
                if (sx < 0 || sy < 0) {
                    continue;
                }
                if (raw) {
                    for (int s = 0; s < dst.samples; s++) {
                        const uint8_t *q = adreno_pixel(
                            g, &src, sx, sy, MIN(s, src.samples - 1), false);

                        memcpy(adreno_pixel(g, &dst, x, y, s, true), q, cpp);
                    }
                    continue;
                }
                if (linear && scaled && !adreno_format_is_int(src_format)) {
                    float sum[4] = { 0 };

                    fx -= 0.5f;
                    fy -= 0.5f;
                    for (int n = 0; n < 4; n++) {
                        int tx = floorf(fx) + (n & 1);
                        int ty = floorf(fy) + (n >> 1);
                        float wx = fx - floorf(fx), wy = fy - floorf(fy);
                        float weight = (n & 1 ? wx : 1 - wx) *
                                       (n & 2 ? wy : 1 - wy);

                        tx = MIN(MAX(tx, 0), src_w - 1) + sx0 - ox;
                        ty = MIN(MAX(ty, 0), src_h - 1) + sy0 - oy;
                        if (tx < 0 || ty < 0) {
                            continue;
                        }
                        average_samples(g, &src, src_format, src_swap,
                                        src_srgb, tx, ty, value);
                        for (int c = 0; c < 4; c++) {
                            sum[c] += value[c].f * weight;
                        }
                    }
                    for (int c = 0; c < 4; c++) {
                        value[c].f = sum[c];
                    }
                } else if (src.samples > 1 &&
                           !adreno_format_is_int(src_format)) {
                    average_samples(g, &src, src_format, src_swap, src_srgb,
                                    sx, sy, value);
                } else {
                    qcom_adreno_unpack(src_format, src_swap, src_srgb,
                                       adreno_pixel(g, &src, sx, sy, 0, false),
                                       value);
                }
            }
            for (int s = 0; s < dst.samples; s++) {
                p = adreno_pixel(g, &dst, x, y, s, true);
                if (partial) {
                    AdrenoValue old[4];

                    qcom_adreno_unpack(format, swap, srgb, p, old);
                    for (int c = 0; c < 4; c++) {
                        if (mask & BIT(c)) {
                            old[c] = value[c];
                        }
                    }
                    qcom_adreno_pack(format, swap, srgb, old, p);
                } else {
                    qcom_adreno_pack(format, swap, srgb, value, p);
                }
            }
        }
    }
}

/* State */

enum {
    LOAD_SHADER                 = 0,    /* samplers, for a texture block */
    LOAD_CONSTANTS              = 1,    /* textures there */
    LOAD_UBO                    = 2,
};

enum {
    LOAD_DIRECT                 = 0,
    LOAD_INDIRECT               = 2,
};

/* CP_LOAD_STATE6: @p are the COUNT dwords of the packet */
void qcom_adreno_load_state(QcomAdreno3d *g, const uint32_t *p, unsigned count)
{
    static const uint8_t stages[16] = {
        STAGE_VS, STAGE_HS, STAGE_DS, STAGE_GS, STAGE_FS, STAGE_CS,
        NUM_STAGES, NUM_STAGES,
        STAGE_VS, STAGE_HS, STAGE_DS, STAGE_GS, STAGE_FS, STAGE_CS,
        NUM_STAGES, NUM_STAGES,
    };
    unsigned first = extract32(p[0], 0, 14), type = extract32(p[0], 14, 2);
    unsigned source = extract32(p[0], 16, 2), block = extract32(p[0], 18, 4);
    unsigned units = extract32(p[0], 22, 10), stage = stages[block];
    uint64_t addr = p[1] | (uint64_t)p[2] << 32;
    unsigned size, max;
    uint32_t *dst;

    if (stage == NUM_STAGES) {
        return;
    }
    if (block < 8) {
        if (type == LOAD_SHADER) {
            dst = g->samplers[stage];
            size = SAMPLER_DWORDS;
            max = NUM_SAMPLERS;
        } else if (type == LOAD_CONSTANTS) {
            dst = g->textures[stage];
            size = TEXTURE_DWORDS;
            max = NUM_TEXTURES;
        } else {
            return;
        }
    } else if (type == LOAD_CONSTANTS) {
        dst = g->consts[stage];
        size = 4;
        max = NUM_CONSTS;
    } else if (type == LOAD_UBO) {
        dst = NULL;
        size = 2;
        max = NUM_UBOS;
    } else {
        /* Shaders are always read from memory */
        return;
    }
    if (source != LOAD_DIRECT && source != LOAD_INDIRECT) {
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: state from source %u\n",
                      source);
        return;
    }
    for (unsigned i = 0; i < units * size; i++) {
        uint32_t value;

        if (first + i / size >= max) {
            break;
        }
        if (source == LOAD_INDIRECT) {
            value = adreno_ldl(g, addr + i * 4);
        } else if (3 + i < count) {
            value = p[3 + i];
        } else {
            break;
        }
        if (dst) {
            dst[first * size + i] = value;
        } else {
            uint64_t *ubo = &g->ubos[stage][first + i / 2];

            *ubo = deposit64(*ubo, i % 2 * 32, 32, value);
        }
    }
}

const VMStateDescription vmstate_qcom_adreno_3d = {
    .name = TYPE_QCOM_ADRENO "-3d",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_2DARRAY(consts, QcomAdreno3d, NUM_STAGES,
                               NUM_CONSTS * 4),
        VMSTATE_UINT32_2DARRAY(textures, QcomAdreno3d, NUM_STAGES,
                               NUM_TEXTURES * TEXTURE_DWORDS),
        VMSTATE_UINT32_2DARRAY(samplers, QcomAdreno3d, NUM_STAGES,
                               NUM_SAMPLERS * SAMPLER_DWORDS),
        VMSTATE_UINT64_2DARRAY(ubos, QcomAdreno3d, NUM_STAGES, NUM_UBOS),
        VMSTATE_UINT64(sample_count, QcomAdreno3d),
        VMSTATE_BUFFER_POINTER_UNSAFE(gmem, QcomAdreno3d, 1, ADRENO_GMEM_SIZE),
        VMSTATE_END_OF_LIST()
    },
};

void qcom_adreno_3d_reset(QcomAdreno3d *g)
{
    memset(g->consts, 0, sizeof(g->consts));
    memset(g->textures, 0, sizeof(g->textures));
    memset(g->samplers, 0, sizeof(g->samplers));
    memset(g->ubos, 0, sizeof(g->ubos));
    memset(g->gmem, 0, ADRENO_GMEM_SIZE);
    g->sample_count = 0;
}

uint64_t qcom_adreno_sample_count(QcomAdreno3d *g)
{
    return g->sample_count;
}

QcomAdreno3d *qcom_adreno_3d_new(QcomAdrenoState *s)
{
    QcomAdreno3d *g = g_new0(QcomAdreno3d, 1);

    g->gpu = s;
    g->gmem = g_malloc0(ADRENO_GMEM_SIZE);
    g->no_page = g_malloc0(ADRENO_PAGE_SIZE);
    g->draw = g_new0(AdrenoDraw, 1);
    for (int i = 0; i < ADRENO_NUM_PAGES; i++) {
        g->pages[i].va = UINT64_MAX;
    }
    return g;
}
