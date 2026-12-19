/*
 * Qualcomm Adreno 600 series GPU, interface between the parts for graphics
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_QCOM_ADRENO_3D_H
#define HW_DISPLAY_QCOM_ADRENO_3D_H

#include "qemu/bitops.h"
#include "qemu/units.h"
#include "hw/display/qcom_tile.h"
#include "qcom_adreno_internal.h"

#define ADRENO_VA_MASK          MAKE_64BIT_MASK(0, 49)
#define ADRENO_GMEM_SIZE        (512 * KiB)

/* Stages, in the order of the state blocks of the command processor */
typedef enum AdrenoStage {
    STAGE_VS,
    STAGE_HS,
    STAGE_DS,
    STAGE_GS,
    STAGE_FS,
    STAGE_CS,
    NUM_STAGES,
} AdrenoStage;

#define NUM_CONSTS              512     /* of 4 dwords */
#define NUM_TEXTURES            64
#define NUM_SAMPLERS            16
#define NUM_UBOS                32
#define TEXTURE_DWORDS          16
#define SAMPLER_DWORDS          4

/* Registers (of a 32 bit word each), with the names in Mesa */
enum {
    REG_RBBM_NC_MODE_CNTL       = 0x0534,
    REG_VSC_CHANNEL_VISIBILITY  = 0x0c38,
    REG_GRAS_CL_CNTL            = 0x8000,
    REG_GRAS_CL_VIEWPORT        = 0x8010,
    REG_GRAS_CL_VIEWPORT_ZCLAMP = 0x8070,
    REG_GRAS_SU_CNTL            = 0x8090,
    REG_GRAS_SU_POINT_MINMAX    = 0x8091,
    REG_GRAS_SU_POINT_SIZE      = 0x8092,
    REG_GRAS_SU_POLY_OFFSET     = 0x8095,
    REG_GRAS_SC_CNTL            = 0x80a0,
    REG_GRAS_SC_MSAA_SAMPLE_POS = 0x80a4,
    REG_GRAS_SC_SCREEN_SCISSOR  = 0x80b0,
    REG_GRAS_SC_VIEWPORT_SCISSOR = 0x80d0,
    REG_GRAS_SC_WINDOW_SCISSOR  = 0x80f0,
    REG_GRAS_A2D_BLT_CNTL       = 0x8400,
    REG_GRAS_A2D_SRC_XMIN       = 0x8401,
    REG_GRAS_A2D_DEST_TL        = 0x8405,
    REG_GRAS_A2D_SCISSOR_TL     = 0x840a,
    REG_RB_CNTL                 = 0x8800,
    REG_RB_RENDER_CNTL          = 0x8801,
    REG_RB_RAS_MSAA_CNTL        = 0x8802,
    REG_RB_PS_OUTPUT_CNTL       = 0x880b,
    REG_RB_PS_MRT_CNTL          = 0x880c,
    REG_RB_PS_OUTPUT_MASK       = 0x880d,
    REG_RB_SRGB_CNTL            = 0x880f,
    REG_RB_MRT                  = 0x8820,
    REG_RB_BLEND_CONSTANT       = 0x8860,
    REG_RB_BLEND_CNTL           = 0x8865,
    REG_RB_DEPTH_CNTL           = 0x8871,
    REG_RB_DEPTH_BUFFER_INFO    = 0x8872,
    REG_RB_DEPTH_BUFFER_PITCH   = 0x8873,
    REG_RB_DEPTH_BUFFER_BASE    = 0x8875,
    REG_RB_DEPTH_GMEM_BASE      = 0x8877,
    REG_RB_DEPTH_BOUND_MIN      = 0x8878,
    REG_RB_STENCIL_CNTL         = 0x8880,
    REG_RB_STENCIL_BUFFER_INFO  = 0x8881,
    REG_RB_STENCIL_BUFFER_PITCH = 0x8882,
    REG_RB_STENCIL_BUFFER_BASE  = 0x8884,
    REG_RB_STENCIL_GMEM_BASE    = 0x8886,
    REG_RB_STENCIL_REF_CNTL     = 0x8887,
    REG_RB_STENCIL_MASK         = 0x8888,
    REG_RB_STENCIL_WRITE_MASK   = 0x8889,
    REG_RB_WINDOW_OFFSET        = 0x8890,
    REG_RB_SAMPLE_COUNTER_CNTL  = 0x8891,
    REG_RB_SAMPLE_COUNTER_BASE  = 0x8892,
    REG_RB_RESOLVE_CNTL_1       = 0x88d1,
    REG_RB_RESOLVE_CNTL_3       = 0x88d3,
    REG_RB_RESOLVE_WINDOW_OFFSET = 0x88d4,
    REG_RB_RESOLVE_GMEM_INFO    = 0x88d5,
    REG_RB_RESOLVE_GMEM_BASE    = 0x88d6,
    REG_RB_RESOLVE_SYSTEM_INFO  = 0x88d7,
    REG_RB_RESOLVE_SYSTEM_BASE  = 0x88d8,
    REG_RB_RESOLVE_SYSTEM_PITCH = 0x88da,
    REG_RB_RESOLVE_CLEAR_COLOR  = 0x88df,
    REG_RB_RESOLVE_OPERATION    = 0x88e3,
    REG_RB_A2D_DEST_INFO        = 0x8c17,
    REG_RB_A2D_DEST_BASE        = 0x8c18,
    REG_RB_A2D_DEST_PITCH       = 0x8c1a,
    REG_RB_A2D_CLEAR_COLOR      = 0x8c2c,
    REG_RB_NC_MODE_CNTL         = 0x8e08,
    REG_VPC_VARYING_INTERP_MODE = 0x9200,
    REG_VPC_VARYING_REPLACE_MODE = 0x9208,
    REG_VPC_REPLACE_MODE_CNTL   = 0x9236,
    REG_VPC_VS_CNTL             = 0x9301,
    REG_PC_RESTART_INDEX        = 0x9803,
    REG_PC_CNTL                 = 0x9b00,
    REG_VFD_CNTL_0              = 0xa000,
    REG_VFD_CNTL_1              = 0xa001,
    REG_VFD_INDEX_OFFSET        = 0xa00e,
    REG_VFD_INSTANCE_START      = 0xa00f,
    REG_VFD_VERTEX_BUFFER       = 0xa010,
    REG_VFD_FETCH_INSTR         = 0xa090,
    REG_VFD_DEST_CNTL           = 0xa0d0,
    REG_SP_VS_OUTPUT_CNTL       = 0xa802,
    REG_SP_VS_OUTPUT            = 0xa803,
    REG_SP_VS_VPC_DEST          = 0xa813,
    REG_SP_VS_BASE              = 0xa81c,
    REG_SP_VS_INSTR_SIZE        = 0xa824,
    REG_SP_PS_BASE              = 0xa983,
    REG_SP_PS_OUTPUT_CNTL       = 0xa98c,
    REG_SP_PS_OUTPUT            = 0xa98e,
    REG_SP_PS_INITIAL_TEX_LOAD_CNTL = 0xa99e,
    REG_SP_PS_INITIAL_TEX_LOAD  = 0xa99f,
    REG_SP_PS_INSTR_SIZE        = 0xab05,
    REG_SP_GFX_BINDLESS_BASE    = 0xab10,
    REG_SP_NC_MODE_CNTL_2       = 0xae04,
    REG_TPL1_GFX_BORDER_COLOR_BASE = 0xb302,
    REG_TPL1_PS_ROTATION_CNTL   = 0xb182,
    REG_TPL1_WINDOW_OFFSET      = 0xb307,
    REG_TPL1_A2D_SRC_INFO       = 0xb4c0,
    REG_TPL1_A2D_SRC_SIZE       = 0xb4c1,
    REG_TPL1_A2D_SRC_BASE       = 0xb4c2,
    REG_TPL1_A2D_SRC_PITCH      = 0xb4c4,
    REG_SP_REG_PROG_ID_0        = 0xb983,
};

/* A component of a pixel, vertex attribute, etc. */
typedef union AdrenoValue {
    uint32_t u;
    int32_t i;
    float f;
} AdrenoValue;

enum {
    SWAP_WZYX,
    SWAP_WXYZ,
    SWAP_ZYXW,
    SWAP_XYZW,
};

enum {
    TILE6_LINEAR                = 0,
    TILE6_2                     = 2,    /* in the memory of the GPU (GMEM) */
    TILE6_3                     = 3,
};

/* Formats which need special treatment somewhere */
enum {
    FMT6_A8_UNORM               = 0x02,
    FMT6_8_UNORM                = 0x03,
    FMT6_8_UINT                 = 0x05,
    FMT6_4_4_4_4_UNORM          = 0x08,
    FMT6_5_5_5_1_UNORM          = 0x0a,
    FMT6_1_5_5_5_UNORM          = 0x0c,
    FMT6_5_6_5_UNORM            = 0x0e,
    FMT6_8_8_UNORM              = 0x0f,
    FMT6_L8_A8_UNORM            = 0x13,
    FMT6_16_UNORM               = 0x15,
    FMT6_8_8_8_8_UNORM          = 0x30,
    FMT6_8_8_8_X8_UNORM         = 0x31,
    FMT6_9_9_9_E5_FLOAT         = 0x35,
    FMT6_10_10_10_2_UNORM       = 0x36,
    FMT6_10_10_10_2_UNORM_DEST  = 0x37,
    FMT6_11_11_10_FLOAT         = 0x42,
    FMT6_32_FLOAT               = 0x4a,
    FMT6_Z24_UNORM_S8_UINT_AS_R8G8B8A8 = 0x91,
    FMT6_Z24_UNORM_S8_UINT      = 0xa0,
    FMT6_Z24_UINT_S8_UINT       = 0xea,
};

typedef enum AdrenoFormatType {
    TYPE_NONE,
    TYPE_UNORM,
    TYPE_SNORM,
    TYPE_UINT,
    TYPE_SINT,
    TYPE_FLOAT,
    TYPE_FIXED,
    TYPE_DEPTH_STENCIL,
    TYPE_FLOAT_11_11_10,
    TYPE_FLOAT_9_9_9_E5,
} AdrenoFormatType;

typedef struct AdrenoFormat {
    uint8_t type;               /* 0: not supported */
    uint8_t cpp;                /* bytes per pixel */
    uint8_t width[4];           /* bits of the components */
} AdrenoFormat;

extern const AdrenoFormat qcom_adreno_formats[256];

static inline bool adreno_format_is_int(unsigned format)
{
    return qcom_adreno_formats[format].type == TYPE_UINT ||
           qcom_adreno_formats[format].type == TYPE_SINT;
}

/* Components of an attribute or pixel. The ones it does not have are 0, 0, 1 */
void qcom_adreno_unpack(unsigned format, unsigned swap, bool srgb,
                        const uint8_t *p, AdrenoValue value[4]);
void qcom_adreno_pack(unsigned format, unsigned swap, bool srgb,
                      const AdrenoValue value[4], uint8_t *p);
float qcom_adreno_half_to_float(uint16_t half);

/* An image or a part of one, in memory or GMEM */
typedef struct AdrenoSurface {
    uint64_t base;
    uint32_t pitch;
    uint8_t mode;
    uint8_t cpp;                /* for one sample */
    uint8_t samples;
    QcomTile tile;
} AdrenoSurface;

typedef struct AdrenoPage {
    uint64_t va;
    uint8_t *ptr;
    void *mapped;
    bool write;
} AdrenoPage;

#define ADRENO_PAGE_BITS        12
#define ADRENO_PAGE_SIZE        (1 << ADRENO_PAGE_BITS)
#define ADRENO_NUM_PAGES        1024

typedef struct Ir3Shader Ir3Shader;
typedef struct AdrenoDraw AdrenoDraw;

struct QcomAdreno3d {
    QcomAdrenoState *gpu;

    /* State which the command processor loads */
    uint32_t consts[NUM_STAGES][NUM_CONSTS * 4];
    uint32_t textures[NUM_STAGES][NUM_TEXTURES * TEXTURE_DWORDS];
    uint32_t samplers[NUM_STAGES][NUM_SAMPLERS * SAMPLER_DWORDS];
    uint64_t ubos[NUM_STAGES][NUM_UBOS];
    uint64_t sample_count;
    uint8_t *gmem;

    /* The rest is not a part of the state of the device */
    AdrenoPage pages[ADRENO_NUM_PAGES];
    bool mapped;
    uint8_t *no_page;
    GHashTable *shaders;
    AdrenoDraw *draw;
    uint32_t *vpc;
    size_t vpc_size;
    uint64_t logged[4];         /* unsupported formats */
};

/*
 * Pointer to memory of the GPU, valid until the end of the page and the call
 * of qcom_adreno_unmap_all()
 */
uint8_t *qcom_adreno_map_page(QcomAdreno3d *g, uint64_t va, bool write);
void qcom_adreno_read(QcomAdreno3d *g, uint64_t va, void *buf, size_t size);

static inline uint8_t *adreno_ptr(QcomAdreno3d *g, uint64_t va, bool write)
{
    AdrenoPage *page = &g->pages[(va >> ADRENO_PAGE_BITS) %
                                 ADRENO_NUM_PAGES];

    if (likely(page->va == (va & ~(uint64_t)(ADRENO_PAGE_SIZE - 1)) &&
               page->write >= write)) {
        return page->ptr + (va & (ADRENO_PAGE_SIZE - 1));
    }
    return qcom_adreno_map_page(g, va, write);
}

static inline uint32_t adreno_ldl(QcomAdreno3d *g, uint64_t va)
{
    return ldl_le_p(adreno_ptr(g, va & ~3ULL, false));
}

void qcom_adreno_surface_init(QcomAdreno3d *g, AdrenoSurface *surface,
                              uint64_t base, uint32_t pitch, unsigned mode,
                              unsigned format, unsigned samples);

/* The 2x2 pixels at even coordinates are in one page */
static inline uint8_t *adreno_pixel(QcomAdreno3d *g, const AdrenoSurface *s,
                                    unsigned x, unsigned y, unsigned sample,
                                    bool write)
{
    uint64_t offset;

    switch (s->mode) {
    case TILE6_3:
        offset = qcom_tile_offset(&s->tile, x, y) + sample * s->cpp;
        return adreno_ptr(g, s->base + offset, write);
    case TILE6_2:
        offset = s->base + y * s->pitch + (x * s->samples + sample) * s->cpp;
        return g->gmem + offset % ADRENO_GMEM_SIZE;
    default:
        offset = (uint64_t)y * s->pitch + (x * s->samples + sample) * s->cpp;
        return adreno_ptr(g, s->base + offset, write);
    }
}

/* Shaders run for this many vertices or pixels together: 16 quads of pixels */
#define LANES                   64
#define NUM_REGS                64      /* of 4 components */

#define FOR_LANES(i)            for (int i = 0; i < LANES; i++)

/* Registers for one thing, for all lanes. Half registers are parts of them. */
typedef union Ir3Vec {
    uint32_t u[LANES];
    int32_t i[LANES];
    float f[LANES];
} Ir3Vec;

typedef struct Ir3Wave {
    Ir3Vec r[NUM_REGS * 4];
    uint32_t live[LANES];       /* all bits are set or clear */
    uint32_t killed[LANES];
    uint32_t *consts;           /* of the stage */
    AdrenoStage stage;
    /* Per quad: values at the vertices of its triangle, the first is for flat */
    const uint32_t *vertex[LANES / 4][4];
    bool swap_axes;             /* of derivatives, for a rotated screen */
    bool half_no_inf;           /* results with 16 bits are never infinite */
    const uint8_t *interp;      /* mode of each component */
} Ir3Wave;

/* Interpolation, see a6xx_varying_interp_mode in Mesa */
enum {
    INTERP_SMOOTH,
    INTERP_FLAT,
    INTERP_ZERO,
    INTERP_ONE,
    /* For points: the place in it */
    INTERP_S,
    INTERP_T,
    INTERP_1_MINUS_T,
};

#define REG_NONE                0xfc    /* r63.x */

const Ir3Shader *qcom_adreno_ir3_get(QcomAdreno3d *g, uint64_t base,
                                     uint32_t instrs);
/* The shader may discard pixels */
bool qcom_adreno_ir3_kills(const Ir3Shader *shader);
void qcom_adreno_ir3_run(QcomAdreno3d *g, const Ir3Shader *shader,
                         Ir3Wave *wave);
void qcom_adreno_ir3_flush(QcomAdreno3d *g);

/* A value of a register as a number */
void qcom_adreno_ir3_get_float(const Ir3Wave *wave, unsigned reg, bool half,
                               float *value);
void qcom_adreno_ir3_get_uint(const Ir3Wave *wave, unsigned reg, bool half,
                              uint32_t *value);

/* Texture access */
typedef enum AdrenoTexOp {
    TEX_SAMPLE,
    TEX_GATHER,
    TEX_FETCH,
    TEX_SIZE,
    TEX_LOD,
} AdrenoTexOp;

typedef enum AdrenoLodMode {
    LOD_IMPLICIT,               /* from the difference in the quad */
    LOD_BIAS,
    LOD_EXPLICIT,
    LOD_GRADIENT,
    LOD_ZERO,
} AdrenoLodMode;

typedef struct AdrenoTexArgs {
    AdrenoTexOp op;
    AdrenoLodMode lod_mode;
    uint8_t component;          /* for a gather */
    bool is_3d;                 /* 3 coordinates */
    bool is_array;
    bool is_shadow;
    const uint32_t *texture[LANES];     /* descriptors */
    const uint32_t *sampler[LANES];
    Ir3Vec coord[3];            /* integers for a fetch */
    Ir3Vec layer;
    Ir3Vec ref;
    Ir3Vec lod;
    Ir3Vec offset[2];
    Ir3Vec grad[4];
    Ir3Vec sample;
    uint32_t mask[LANES];
    Ir3Vec result[4];
} AdrenoTexArgs;

void qcom_adreno_texture(QcomAdreno3d *g, AdrenoTexArgs *args);

static inline uint64_t adreno_reg64(QcomAdreno3d *g, uint32_t reg)
{
    return g->gpu->regs[reg] | (uint64_t)g->gpu->regs[reg + 1] << 32;
}

#endif
