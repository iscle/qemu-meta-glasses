/*
 * Qualcomm Adreno 600 series GPU: shaders
 *
 * An interpreter for the instruction set "ir3", which is documented in Mesa
 * (src/freedreno/isa). A wave of vertices or pixels runs together, and each
 * operation is a loop over all its lanes, which compilers can turn into vector
 * instructions of the host. Lanes may take different branches: then the ones
 * with the lowest address run, until they meet the others.
 *
 * A half register is a part of a full one ("merged registers"). Operations
 * with 16-bit floating point numbers calculate with 32 bits, and round the
 * result.
 *
 * Missing: access to buffers and images other than constants and textures,
 * subgroup operations, and everything that only compute shaders have.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qcom_adreno_3d.h"
#include "trace.h"

#include <math.h>

/* Operations: the category and the number of the instruction in it */
#define OP(cat, opc)            ((cat) << 7 | (opc))

enum {
    OP_NOP                      = OP(0, 0),
    OP_BRANCH                   = OP(0, 1),
    OP_JUMP                     = OP(0, 2),
    OP_CALL                     = OP(0, 3),
    OP_RET                      = OP(0, 4),
    OP_KILL                     = OP(0, 5),
    OP_END                      = OP(0, 6),
    OP_GETLAST                  = OP(0, 20),
    OP_GETONE                   = OP(0, 21),
    OP_SHPS                     = OP(0, 23),
    OP_SHPE                     = OP(0, 24),

    OP_MOV                      = OP(1, 0),
    OP_MOV_MULTI                = OP(1, 2),

    OP_ADD_F                    = OP(2, 0),
    OP_MIN_F                    = OP(2, 1),
    OP_MAX_F                    = OP(2, 2),
    OP_MUL_F                    = OP(2, 3),
    OP_SIGN_F                   = OP(2, 4),
    OP_CMPS_F                   = OP(2, 5),
    OP_ABSNEG_F                 = OP(2, 6),
    OP_FLOOR_F                  = OP(2, 9),
    OP_CEIL_F                   = OP(2, 10),
    OP_RNDNE_F                  = OP(2, 11),
    OP_RNDAZ_F                  = OP(2, 12),
    OP_TRUNC_F                  = OP(2, 13),
    OP_ADD_U                    = OP(2, 16),
    OP_ADD_S                    = OP(2, 17),
    OP_SUB_U                    = OP(2, 18),
    OP_SUB_S                    = OP(2, 19),
    OP_CMPS_U                   = OP(2, 20),
    OP_CMPS_S                   = OP(2, 21),
    OP_MIN_U                    = OP(2, 22),
    OP_MIN_S                    = OP(2, 23),
    OP_MAX_U                    = OP(2, 24),
    OP_MAX_S                    = OP(2, 25),
    OP_ABSNEG_S                 = OP(2, 26),
    OP_AND_B                    = OP(2, 28),
    OP_OR_B                     = OP(2, 29),
    OP_NOT_B                    = OP(2, 30),
    OP_XOR_B                    = OP(2, 31),
    OP_MUL_U24                  = OP(2, 48),
    OP_MUL_S24                  = OP(2, 49),
    OP_MULL_U                   = OP(2, 50),
    OP_BFREV_B                  = OP(2, 51),
    OP_CLZ_S                    = OP(2, 52),
    OP_CLZ_B                    = OP(2, 53),
    OP_SHL_B                    = OP(2, 54),
    OP_SHR_B                    = OP(2, 55),
    OP_ASHR_B                   = OP(2, 56),
    OP_BARY_F                   = OP(2, 57),
    OP_MGEN_B                   = OP(2, 58),
    OP_GETBIT_B                 = OP(2, 59),
    OP_CBITS_B                  = OP(2, 61),
    OP_FLAT_B                   = OP(2, 64),    /* shares a number */

    OP_MAD_U16                  = OP(3, 0),
    OP_MADSH_U16                = OP(3, 1),
    OP_MAD_S16                  = OP(3, 2),
    OP_MADSH_M16                = OP(3, 3),
    OP_MAD_U24                  = OP(3, 4),
    OP_MAD_S24                  = OP(3, 5),
    OP_MAD_F16                  = OP(3, 6),
    OP_MAD_F32                  = OP(3, 7),
    OP_SEL_B16                  = OP(3, 8),
    OP_SEL_B32                  = OP(3, 9),
    OP_SEL_F32                  = OP(3, 13),
    OP_SAD_S32                  = OP(3, 15),
    /* Other encoding */
    OP_SHRM                     = OP(3, 16 + 8),
    OP_SHLM                     = OP(3, 16 + 9),
    OP_SHRG                     = OP(3, 16 + 10),
    OP_SHLG                     = OP(3, 16 + 11),
    OP_ANDG                     = OP(3, 16 + 12),

    OP_RCP                      = OP(4, 0),
    OP_RSQ                      = OP(4, 1),
    OP_LOG2                     = OP(4, 2),
    OP_EXP2                     = OP(4, 3),
    OP_SIN                      = OP(4, 4),
    OP_COS                      = OP(4, 5),
    OP_SQRT                     = OP(4, 6),
    OP_HRSQ                     = OP(4, 9),
    OP_HLOG2                    = OP(4, 10),
    OP_HEXP2                    = OP(4, 11),

    OP_ISAM                     = OP(5, 0),
    OP_ISAML                    = OP(5, 1),
    OP_ISAMM                    = OP(5, 2),
    OP_SAM                      = OP(5, 3),
    OP_SAMB                     = OP(5, 4),
    OP_SAML                     = OP(5, 5),
    OP_SAMGQ                    = OP(5, 6),
    OP_GETLOD                   = OP(5, 7),
    OP_GETSIZE                  = OP(5, 10),
    OP_GETBUF                   = OP(5, 11),
    OP_DSX                      = OP(5, 14),
    OP_DSY                      = OP(5, 15),
    OP_GATHER4R                 = OP(5, 16),
    OP_GATHER4A                 = OP(5, 19),
    OP_DSXPP                    = OP(5, 24),
    OP_DSYPP                    = OP(5, 25),

    OP_LDC                      = OP(6, 0),
    OP_LDC_K                    = OP(6, 1),
    OP_LDLV                     = OP(6, 2),
    OP_STC                      = OP(6, 3),

    OP_UNKNOWN                  = OP(7, 0),
};

typedef enum Ir3Type {
    T_F16,
    T_F32,
    T_U16,
    T_U32,
    T_S16,
    T_S32,
    T_U8,
    T_U8_32,
} Ir3Type;

typedef enum Ir3SrcKind {
    SRC_GPR,
    SRC_CONST,
    SRC_IMM,
    SRC_GPR_REL,
    SRC_CONST_REL,
} Ir3SrcKind;

typedef struct Ir3Src {
    uint8_t kind;
    bool half;
    bool neg;
    bool abs;
    bool table;                 /* immediate floating point number */
    int16_t reg;
    uint32_t imm;
} Ir3Src;

enum {
    /* Of cat0: kinds of branches */
    BR_BR,
    BR_AO,
    BR_AA,
    BR_AC,
    BR_ANY,
    BR_ALL,
    BR_X,
};

typedef struct Ir3Op {
    uint16_t op;
    bool join;                  /* a branch goes here */
    bool dst_half;
    bool dst_rel;
    bool sat;
    uint8_t cond;
    uint8_t type[2];            /* of source and destination */
    uint8_t dst[4];
    uint8_t num;                /* of sources and destinations of a mov */
    uint32_t target;
    Ir3Src src[4];
    uint64_t raw;
} Ir3Op;

struct Ir3Shader {
    uint64_t base;
    uint32_t size;              /* in bytes */
    uint8_t *code;
    Ir3Op *ops;
    unsigned num_ops;
    bool kills;
};

#define REG_A0                  0xf4
#define REG_A1                  0xf5
#define REG_P0                  0xf8
#define REG_SHARED              0xc0
/* Four which shaders can not use, for results of an instruction that repeats */
#define REG_TEMP                0xfc

static const float float_table[16] = {
    0, 0.5f, 1, 2, M_E, M_PI, M_1_PI, M_LN2, M_LOG2E, M_LN2 / M_LN10,
    M_LN10 / M_LN2, 4,
};

/* Decoder */

static bool type_is_half(Ir3Type type)
{
    return type != T_F32 && type != T_U32 && type != T_S32;
}

static bool type_is_float(Ir3Type type)
{
    return type == T_F16 || type == T_F32;
}

/* Source with 16 bits, as in the categories 2 and 4 */
static Ir3Src decode_src(uint32_t v, bool half)
{
    Ir3Src s = {
        .half = half,
        .neg = extract32(v, 14, 1),
        .abs = extract32(v, 15, 1),
    };

    if (v & BIT(12)) {
        s.kind = SRC_CONST;
        s.reg = extract32(v, 0, 11);
    } else if (v & BIT(13)) {
        s.kind = SRC_IMM;
        if (v & BIT(11)) {
            s.table = true;
            s.imm = v & 0xf;
        } else {
            s.imm = sextract32(v, 0, 11);
        }
    } else if (v & BIT(11)) {
        s.kind = v & BIT(10) ? SRC_CONST_REL : SRC_GPR_REL;
        s.reg = sextract32(v, 0, 10);
    } else {
        s.kind = SRC_GPR;
        s.reg = extract32(v, 0, 8);
    }
    return s;
}

/* Source with 13 bits, as in category 3 */
static Ir3Src decode_src3(uint32_t v, bool half, bool alt)
{
    Ir3Src s = { .half = half };

    if (v & BIT(12)) {
        if (alt) {
            s.kind = SRC_IMM;
            s.imm = extract32(v, 0, 12);
        } else {
            s.kind = SRC_CONST;
            s.reg = extract32(v, 0, 11);
        }
    } else if (v & BIT(11)) {
        s.kind = v & BIT(10) ? SRC_CONST_REL : SRC_GPR_REL;
        s.reg = sextract32(v, 0, 10);
    } else {
        s.kind = SRC_GPR;
        s.reg = extract32(v, 0, 8);
    }
    return s;
}

/* The next one for an instruction with (r) on this source */
static void advance_src(Ir3Src *s, unsigned n)
{
    if (s->kind != SRC_IMM) {
        s->reg += n;
    } else if (!s->table) {
        s->imm += n;
    }
}

static void decode_cat0(uint64_t v, uint32_t pc, Ir3Op *op)
{
    static const uint8_t low[16] = {
        OP_NOP, OP_BRANCH, OP_JUMP, OP_CALL, OP_RET, OP_KILL, OP_END,
    };
    unsigned opc = extract64(v, 55, 4);

    op->target = pc + (int32_t)v;
    if (extract64(v, 49, 1)) {
        switch (opc) {
        case 4:
            op->op = OP_GETLAST;
            break;
        case 5:
            op->op = OP_GETONE;
            break;
        case 7:
            op->op = OP_SHPS;
            break;
        case 8:
            op->op = OP_SHPE;
            break;
        default:
            op->op = OP_UNKNOWN;
            break;
        }
        return;
    }
    op->op = opc < 7 ? low[opc] : OP_UNKNOWN;
    op->cond = op->op == OP_BRANCH ? extract64(v, 37, 3) : BR_BR;
    for (int i = 0; i < 2; i++) {
        op->src[i].kind = SRC_GPR;
        op->src[i].reg = REG_P0 + extract64(v, i ? 46 : 53, 2);
        op->src[i].neg = extract64(v, i ? 45 : 52, 1);
    }
}

/* Both as numbers of half registers: two for a full one */
static bool registers_overlap(int a, bool a_half, int b, bool b_half)
{
    if (a >= REG_SHARED || b >= REG_SHARED) {
        return a == b;
    }
    a = a_half ? a : a * 2;
    b = b_half ? b : b * 2;
    return a < b + (b_half ? 1 : 2) && b < a + (a_half ? 1 : 2);
}

/*
 * A result takes some cycles until it is in the register, thus a repetition
 * still reads the value from before the instruction. Put the results into
 * temporary registers first if this makes a difference.
 */
static unsigned delay_results(Ir3Op *op, unsigned count)
{
    bool conflict = false;

    for (unsigned i = 1; i < count; i++) {
        for (unsigned n = 0; n < ARRAY_SIZE(op->src); n++) {
            const Ir3Src *s = &op[i].src[n];

            for (unsigned k = 0; k < i; k++) {
                conflict |= s->kind == SRC_GPR_REL ||
                            (s->kind == SRC_GPR &&
                             registers_overlap(s->reg, s->half, op[k].dst[0],
                                               op[k].dst_half));
            }
        }
    }
    if (!conflict || op->dst_rel) {
        return count;
    }
    for (unsigned i = 0; i < count; i++) {
        Ir3Type type = op[i].dst_half ? T_U16 : T_U32;

        op[count + i] = (Ir3Op) {
            .op = OP_MOV,
            .dst = { op[i].dst[0] },
            .dst_half = op[i].dst_half,
            .type = { type, type },
            .num = 1,
            .src = {
                { .kind = SRC_GPR, .half = op[i].dst_half,
                  .reg = REG_TEMP + i },
            },
        };
        op[i].dst[0] = REG_TEMP + i;
    }
    return count * 2;
}

static unsigned decode_cat1(uint64_t v, Ir3Op *op)
{
    unsigned repeat = extract64(v, 40, 2);
    unsigned opc = extract64(v, 57, 2);
    unsigned count = 1;

    op->type[0] = extract64(v, 50, 3);
    op->type[1] = extract64(v, 46, 3);
    op->cond = extract64(v, 55, 2);
    op->dst[0] = extract64(v, 32, 8);
    op->dst_half = type_is_half(op->type[1]);
    op->num = 1;
    if (opc == 2) {
        unsigned src[4] = { 0 }, dst[4] = { 0 };

        op->op = OP_MOV_MULTI;
        switch (repeat) {
        case 0:         /* swz */
            op->num = 2;
            dst[0] = extract64(v, 32, 8);
            dst[1] = extract64(v, 16, 8);
            src[0] = extract64(v, 0, 8);
            src[1] = extract64(v, 8, 8);
            break;
        case 1:         /* gat */
            op->num = 4;
            for (int i = 0; i < 4; i++) {
                src[i] = extract64(v, i * 8, 8);
                dst[i] = extract64(v, 32, 8) + i;
            }
            break;
        case 2:         /* sct */
            op->num = 4;
            for (int i = 0; i < 4; i++) {
                src[i] = extract64(v, 0, 8) + i;
                dst[i] = i ? extract64(v, i * 8, 8) : extract64(v, 32, 8);
            }
            break;
        default:
            op->op = OP_UNKNOWN;
            break;
        }
        for (int i = 0; i < 4; i++) {
            op->src[i].kind = SRC_GPR;
            op->src[i].half = type_is_half(op->type[0]);
            op->src[i].reg = src[i];
            op->dst[i] = dst[i];
        }
        return 1;
    }
    if (opc != 0) {
        op->op = OP_UNKNOWN;
        return 1;
    }
    op->op = OP_MOV;
    op->dst_rel = extract64(v, 49, 1);
    op->src[0].half = type_is_half(op->type[0]);
    switch (extract64(v, 53, 2)) {
    case 0:
        if (v & BIT(11)) {
            op->src[0].kind = v & BIT(10) ? SRC_CONST_REL : SRC_GPR_REL;
            op->src[0].reg = sextract64(v, 0, 10);
        } else {
            op->src[0].kind = SRC_GPR;
            op->src[0].reg = extract64(v, 0, 8);
        }
        break;
    case 1:
        op->src[0].kind = SRC_CONST;
        op->src[0].reg = extract64(v, 0, 11);
        break;
    case 2:
        op->src[0].kind = SRC_IMM;
        op->src[0].imm = v;
        break;
    default:
        op->op = OP_UNKNOWN;
        break;
    }
    for (; count <= repeat; count++) {
        op[count] = op[0];
        op[count].dst[0] += count;
        if (extract64(v, 43, 1)) {
            op[count].src[0].reg += count;
        }
    }
    return delay_results(op, count);
}

static unsigned decode_cat2_4(uint64_t v, unsigned cat, Ir3Op *op)
{
    bool full = extract64(v, 52, 1), conv = extract64(v, 46, 1);
    unsigned opc = extract64(v, 53, 6);
    unsigned repeat = extract64(v, 40, 2), count = 1;

    op->op = OP(cat, opc);
    if (op->op == OP_BARY_F && extract64(v, 50, 1)) {
        op->op = OP_FLAT_B;
    }
    op->dst[0] = extract64(v, 32, 8);
    op->dst_half = full == conv && op->dst[0] < REG_P0;
    op->sat = extract64(v, 42, 1);
    op->cond = extract64(v, 48, 3);
    op->src[0] = decode_src(extract64(v, 0, 16), !full);
    op->src[1] = decode_src(extract64(v, 16, 16), !full);
    for (; count <= repeat; count++) {
        op[count] = op[0];
        op[count].dst[0] += count;
        if (extract64(v, 43, 1)) {
            advance_src(&op[count].src[0], count);
        }
        if (cat == 2 && extract64(v, 51, 1)) {
            advance_src(&op[count].src[1], count);
        }
    }
    return delay_results(op, count);
}

static unsigned decode_cat3(uint64_t v, Ir3Op *op)
{
    unsigned opc = extract64(v, 55, 4);
    unsigned repeat = extract64(v, 40, 2), count = 1;
    bool conv = extract64(v, 46, 1), alt = extract64(v, 13, 1);
    /* Numbers of the operations with half registers */
    bool full = alt ? extract64(v, 42, 1) : !(0x5545 & BIT(opc));

    op->op = OP(3, opc + (alt ? 16 : 0));
    op->dst[0] = extract64(v, 32, 8);
    op->dst_half = full == conv;
    op->sat = !alt && extract64(v, 42, 1);
    op->src[0] = decode_src3(extract64(v, 0, 13), !full, alt);
    op->src[1].kind = SRC_GPR;
    op->src[1].half = !full;
    op->src[1].reg = extract64(v, 47, 8);
    op->src[2] = decode_src3(extract64(v, 16, 13), !full, alt);
    op->src[0].neg = extract64(v, 14, 1);
    op->src[1].neg = extract64(v, 30, 1);
    op->src[2].neg = extract64(v, 31, 1);
    for (; count <= repeat; count++) {
        op[count] = op[0];
        op[count].dst[0] += count;
        if (extract64(v, 43, 1)) {
            advance_src(&op[count].src[0], count);
        }
        if (extract64(v, 15, 1)) {
            advance_src(&op[count].src[1], count);
        }
        if (extract64(v, 29, 1)) {
            advance_src(&op[count].src[2], count);
        }
    }
    return delay_results(op, count);
}

static void decode_cat5(uint64_t v, Ir3Op *op)
{
    op->op = OP(5, extract64(v, 54, 5));
    op->dst[0] = extract64(v, 32, 8);
    op->type[1] = extract64(v, 44, 3);
    op->dst_half = type_is_half(op->type[1]);
}

static void decode_cat6(uint64_t v, Ir3Op *op)
{
    unsigned opc = extract64(v, 54, 5);

    op->op = OP_UNKNOWN;
    op->type[1] = extract64(v, 49, 3);
    op->dst_half = type_is_half(op->type[1]);
    op->dst[0] = extract64(v, 32, 8);
    if (opc == 0 && extract64(v, 14, 6) == 0x1e && extract64(v, 22, 1)) {
        op->op = extract64(v, 52, 2) == 3 ? OP_LDC_K : OP_LDC;
    } else if (opc == 0x1f) {
        op->op = OP_LDLV;
    } else if (opc == 0x1c) {
        op->op = OP_STC;
    }
}

static void decode(Ir3Shader *shader)
{
    unsigned num = shader->size / 8;
    g_autofree uint32_t *map = g_new(uint32_t, num + 1);
    unsigned n = 0;

    /* Up to four for an instruction which repeats, and as many for results */
    shader->ops = g_new0(Ir3Op, num * 8 + 1);
    for (unsigned pc = 0; pc < num; pc++) {
        uint64_t v = ldq_le_p(shader->code + pc * 8);
        Ir3Op *op = &shader->ops[n];

        map[pc] = n;
        switch (extract64(v, 61, 3)) {
        case 0:
            decode_cat0(v, pc, op);
            if (op->op == OP_KILL) {
                shader->kills = true;
            } else if (op->op == OP_NOP || op->op == OP_SHPS ||
                       op->op == OP_SHPE) {
                /* Nothing to do, and no address is of interest */
                memset(op, 0, sizeof(*op));
                continue;
            }
            n++;
            break;
        case 1:
            n += decode_cat1(v, op);
            break;
        case 2:
            n += decode_cat2_4(v, 2, op);
            break;
        case 3:
            n += decode_cat3(v, op);
            break;
        case 4:
            n += decode_cat2_4(v, 4, op);
            break;
        case 5:
            decode_cat5(v, op);
            n++;
            break;
        case 6:
            decode_cat6(v, op);
            n++;
            break;
        case 7:
            /* Barriers: everything is already in order */
            continue;
        }
        while (op < &shader->ops[n]) {
            op++->raw = v;
        }
    }
    map[num] = n;
    shader->ops[n].op = OP_END;
    shader->num_ops = n + 1;
    for (unsigned i = 0; i < n; i++) {
        Ir3Op *op = &shader->ops[i];

        if (op->op == OP_BRANCH || op->op == OP_JUMP || op->op == OP_CALL ||
            op->op == OP_GETONE || op->op == OP_GETLAST) {
            op->target = map[MIN(op->target, num)];
            shader->ops[op->target].join = true;
        }
    }
}

static void free_shader(gpointer opaque)
{
    Ir3Shader *shader = opaque;

    g_free(shader->code);
    g_free(shader->ops);
    g_free(shader);
}

void qcom_adreno_ir3_flush(QcomAdreno3d *g)
{
    g_clear_pointer(&g->shaders, g_hash_table_destroy);
}

#define MAX_SHADERS             1024
#define MAX_INSTRS              65536

const Ir3Shader *qcom_adreno_ir3_get(QcomAdreno3d *g, uint64_t base,
                                     uint32_t instrs)
{
    uint32_t size = MIN(instrs, MAX_INSTRS) * 8;
    g_autofree uint8_t *code = g_malloc(size);
    Ir3Shader *shader;

    if (!g->shaders) {
        g->shaders = g_hash_table_new_full(g_int64_hash, g_int64_equal, NULL,
                                           free_shader);
    }
    qcom_adreno_read(g, base, code, size);
    shader = g_hash_table_lookup(g->shaders, &base);
    if (shader && shader->size == size &&
        !memcmp(shader->code, code, size)) {
        return shader;
    }
    if (g_hash_table_size(g->shaders) >= MAX_SHADERS) {
        g_hash_table_remove_all(g->shaders);
    }
    shader = g_new0(Ir3Shader, 1);
    shader->base = base;
    shader->size = size;
    shader->code = g_steal_pointer(&code);
    decode(shader);
    trace_qcom_adreno_shader(base, size / 8, shader->num_ops);
    g_hash_table_replace(g->shaders, &shader->base, shader);
    return shader;
}

bool qcom_adreno_ir3_kills(const Ir3Shader *shader)
{
    return shader->kills;
}

/* Registers */

static inline uint32_t float_bits(float f)
{
    AdrenoValue v = { .f = f };

    return v.u;
}

static inline float bits_float(uint32_t u)
{
    AdrenoValue v = { .u = u };

    return v.f;
}

/* Both without branches, for vectors */
static inline float half_to_float(uint32_t half)
{
    uint32_t bits = (half & 0x7fff) << 13;
    uint32_t exp = bits & 0x0f800000;
    uint32_t normal = bits + ((127 - 15) << 23);
    uint32_t special = bits + ((255 - 31) << 23);
    uint32_t denormal = float_bits(bits_float(normal + (1 << 23)) -
                                   bits_float(113 << 23));

    bits = exp == 0 ? denormal : exp == 0x0f800000 ? special : normal;
    return bits_float(bits | (half & 0x8000) << 16);
}

static inline uint32_t float_to_half(float f)
{
    uint32_t bits = float_bits(f), sign = bits >> 16 & 0x8000;
    uint32_t abs = bits & 0x7fffffff;
    uint32_t magic = ((127 - 15) + (24 - 11)) << 23;
    uint32_t special = abs > 0x7f800000 ? 0x7e00 : 0x7c00;
    uint32_t denormal = float_bits(bits_float(abs) + bits_float(magic)) -
                        magic;
    uint32_t normal = (abs - ((127 - 15) << 23) + 0xfff + (abs >> 13 & 1)) >>
                      13;

    return sign | (abs >= 0x477ff000 ? special :
                   abs < (113 << 23) ? denormal : normal);
}

/* Find the place of a half register */
static bool half_position(unsigned *reg, unsigned *shift)
{
    if (*reg >= REG_A0) {
        return false;
    }
    *shift = (*reg & 1) * 16;
    *reg = *reg >= REG_SHARED ? REG_SHARED + (*reg - REG_SHARED) / 2 :
                                *reg / 2;
    return true;
}

typedef enum Ir3As {
    AS_U,                       /* unsigned number */
    AS_S,                       /* signed number */
    AS_B,                       /* bits */
    AS_F,                       /* floating point number, with 32 bits */
} Ir3As;

static void get_half(const Ir3Vec *r, unsigned shift, Ir3As as, Ir3Vec *t)
{
    switch (as) {
    case AS_F:
        FOR_LANES(i) {
            t->f[i] = half_to_float(r->u[i] >> shift & 0xffff);
        }
        break;
    case AS_S:
        FOR_LANES(i) {
            t->i[i] = (int32_t)(r->u[i] << (16 - shift)) >> 16;
        }
        break;
    default:
        FOR_LANES(i) {
            t->u[i] = r->u[i] >> shift & 0xffff;
        }
        break;
    }
}

static uint32_t const_value(const Ir3Wave *w, int reg, bool half, Ir3As as)
{
    uint32_t v = reg >= 0 && reg < NUM_CONSTS * 4 ? w->consts[reg] : 0;

    /* Constants have 32 bits also for half registers */
    if (half && as != AS_F) {
        v = as == AS_S ? (uint32_t)(int16_t)v : v & 0xffff;
    }
    return v;
}

static const Ir3Vec *get_src(const Ir3Wave *w, const Ir3Src *s, Ir3As as,
                             Ir3Vec *t)
{
    const Ir3Vec *r = t;
    unsigned shift, reg;
    uint32_t v;

    switch (s->kind) {
    case SRC_GPR:
        reg = s->reg & 0xff;
        if (s->half && half_position(&reg, &shift)) {
            get_half(&w->r[reg], shift, as, t);
        } else {
            r = &w->r[reg];
        }
        break;
    case SRC_CONST:
        v = const_value(w, s->reg, s->half, as);
        FOR_LANES(i) {
            t->u[i] = v;
        }
        break;
    case SRC_IMM:
        v = s->imm;
        if (s->table) {
            v = float_bits(float_table[v]);
            if (s->half && as != AS_F) {
                v = float_to_half(bits_float(v));
            }
        } else if (s->half) {
            v = as == AS_F ? float_bits(half_to_float(v & 0xffff)) :
                as == AS_S ? v : v & 0xffff;
        }
        FOR_LANES(i) {
            t->u[i] = v;
        }
        break;
    case SRC_CONST_REL:
        FOR_LANES(i) {
            t->u[i] = const_value(w, (int16_t)w->r[REG_A0].u[i] + s->reg,
                                  s->half, as);
        }
        break;
    case SRC_GPR_REL:
        FOR_LANES(i) {
            reg = ((int16_t)w->r[REG_A0].u[i] + s->reg) & 0xff;
            if (s->half && half_position(&reg, &shift)) {
                v = w->r[reg].u[i] >> shift & 0xffff;
                t->u[i] = as == AS_F ? float_bits(half_to_float(v)) :
                          as == AS_S ? (uint32_t)(int16_t)v : v;
            } else {
                t->u[i] = w->r[reg].u[i];
            }
        }
        break;
    }
    if (!s->neg && !s->abs) {
        return r;
    }
    switch (as) {
    case AS_F:
        v = s->abs ? 0x7fffffff : 0xffffffff;
        reg = s->neg ? 0x80000000 : 0;
        FOR_LANES(i) {
            t->u[i] = (r->u[i] & v) ^ reg;
        }
        break;
    case AS_B:
        FOR_LANES(i) {
            t->u[i] = ~r->u[i];
        }
        break;
    default:
        FOR_LANES(i) {
            uint32_t a = s->abs && r->i[i] < 0 ? -r->u[i] : r->u[i];

            t->u[i] = s->neg ? -a : a;
        }
        break;
    }
    return t;
}

/* @mask: lanes to write, all if this is NULL */
static void put_bits(Ir3Wave *w, unsigned reg, bool half, const Ir3Vec *v,
                     const uint32_t *mask)
{
    unsigned shift;
    Ir3Vec *r;

    if (half && half_position(&reg, &shift)) {
        uint32_t keep = 0xffff0000u >> shift;

        r = &w->r[reg];
        if (mask) {
            FOR_LANES(i) {
                uint32_t m = mask[i] & ~keep;

                r->u[i] = (r->u[i] & ~m) | (v->u[i] << shift & m);
            }
        } else {
            FOR_LANES(i) {
                r->u[i] = (r->u[i] & keep) | (v->u[i] & 0xffff) << shift;
            }
        }
        return;
    }
    r = &w->r[reg & 0xff];
    if (mask) {
        FOR_LANES(i) {
            r->u[i] = (r->u[i] & ~mask[i]) | (v->u[i] & mask[i]);
        }
    } else {
        memcpy(r, v, sizeof(*r));
    }
}

static void results_to_half(const Ir3Wave *w, Ir3Vec *v)
{
    if (w->half_no_inf) {
        /* The greatest finite number instead */
        FOR_LANES(i) {
            uint32_t half = float_to_half(v->f[i]);

            v->u[i] = half - ((half & 0x7fff) == 0x7c00);
        }
    } else {
        FOR_LANES(i) {
            v->u[i] = float_to_half(v->f[i]);
        }
    }
}

static void put_float(Ir3Wave *w, unsigned reg, bool half, bool sat,
                      Ir3Vec *v, const uint32_t *mask)
{
    if (sat) {
        FOR_LANES(i) {
            float f = v->f[i] > 0 ? v->f[i] : 0;

            v->f[i] = f < 1 ? f : 1;
        }
    }
    if (half) {
        results_to_half(w, v);
    }
    put_bits(w, reg, half, v, mask);
}

void qcom_adreno_ir3_get_float(const Ir3Wave *w, unsigned reg, bool half,
                               float *value)
{
    Ir3Src s = { .kind = SRC_GPR, .half = half, .reg = reg };
    Ir3Vec t;

    memcpy(value, get_src(w, &s, AS_F, &t), sizeof(t));
}

void qcom_adreno_ir3_get_uint(const Ir3Wave *w, unsigned reg, bool half,
                              uint32_t *value)
{
    Ir3Src s = { .kind = SRC_GPR, .half = half, .reg = reg };
    Ir3Vec t;

    memcpy(value, get_src(w, &s, AS_U, &t), sizeof(t));
}

/* Operations */

static int32_t float_to_int(float f)
{
    return f >= 2147483648.0f ? INT32_MAX : f > -2147483648.0f ? (int32_t)f :
           isnan(f) ? 0 : INT32_MIN;
}

static uint32_t float_to_uint(float f)
{
    return f >= 4294967296.0f ? UINT32_MAX : f > 0 ? (uint32_t)f : 0;
}

/* Conversion of a value with the type of the source */
static void do_mov(Ir3Wave *w, const Ir3Op *op, const Ir3Vec *s, Ir3Vec *d)
{
    Ir3Type from = op->type[0], to = op->type[1];

    if (type_is_float(from) == type_is_float(to)) {
        memcpy(d, s, sizeof(*d));
        if (from == T_U8 || from == T_U8_32 || to == T_U8) {
            FOR_LANES(i) {
                d->u[i] &= 0xff;
            }
        }
    } else if (type_is_float(to)) {
        if (from == T_S16 || from == T_S32) {
            FOR_LANES(i) {
                d->f[i] = s->i[i];
            }
        } else {
            FOR_LANES(i) {
                d->f[i] = from == T_U8 ? s->u[i] & 0xff : s->u[i];
            }
        }
    } else {
        FOR_LANES(i) {
            float f = s->f[i];

            f = op->cond == 1 ? rintf(f) : op->cond == 2 ? ceilf(f) :
                op->cond == 3 ? floorf(f) : f;
            switch (to) {
            case T_S32:
                d->i[i] = float_to_int(f);
                break;
            case T_S16:
                d->i[i] = MIN(MAX(float_to_int(f), INT16_MIN), INT16_MAX);
                break;
            case T_U32:
                d->u[i] = float_to_uint(f);
                break;
            case T_U16:
                d->u[i] = MIN(float_to_uint(f), UINT16_MAX);
                break;
            default:
                d->u[i] = MIN(float_to_uint(f), UINT8_MAX);
                break;
            }
        }
    }
}

static Ir3As type_as(Ir3Type type)
{
    return type_is_float(type) ? AS_F :
           type == T_S16 || type == T_S32 ? AS_S : AS_U;
}

static void exec_mov(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    Ir3Vec t[4], d[4];

    for (int n = 0; n < op->num; n++) {
        do_mov(w, op, get_src(w, &op->src[n], type_as(op->type[0]), &t[n]),
               &d[n]);
        if (op->type[1] == T_F16) {
            results_to_half(w, &d[n]);
        }
    }
    if (op->dst_rel) {
        /* Each lane can have another destination */
        FOR_LANES(i) {
            unsigned reg = ((int16_t)w->r[REG_A0].u[i] + op->dst[0]) & 0xff;
            unsigned shift;

            if (mask && !mask[i]) {
                continue;
            }
            if (op->dst_half && half_position(&reg, &shift)) {
                w->r[reg].u[i] = deposit32(w->r[reg].u[i], shift, 16,
                                           d[0].u[i]);
            } else {
                w->r[reg].u[i] = d[0].u[i];
            }
        }
        return;
    }
    for (int n = 0; n < op->num; n++) {
        put_bits(w, op->dst[n], op->dst_half, &d[n], mask);
    }
}

#define COMPARE(t, field) do { \
        switch (op->cond) { \
        case 0: \
            FOR_LANES(i) { d.u[i] = a->field[i] < b->field[i]; } \
            break; \
        case 1: \
            FOR_LANES(i) { d.u[i] = a->field[i] <= b->field[i]; } \
            break; \
        case 2: \
            FOR_LANES(i) { d.u[i] = a->field[i] > b->field[i]; } \
            break; \
        case 3: \
            FOR_LANES(i) { d.u[i] = a->field[i] >= b->field[i]; } \
            break; \
        case 4: \
            FOR_LANES(i) { d.u[i] = a->field[i] == b->field[i]; } \
            break; \
        default: \
            FOR_LANES(i) { d.u[i] = a->field[i] != b->field[i]; } \
            break; \
        } \
    } while (0)

static void exec_bary(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    Ir3Vec ta, d;
    const Ir3Vec *loc = get_src(w, &op->src[0], AS_U, &ta);
    const Ir3Vec *bi = &w->r[op->src[1].reg & 0xff];
    const Ir3Vec *bj = &w->r[(op->src[1].reg + 1) & 0xff];
    bool is_float = op->op == OP_BARY_F;

    for (int quad = 0; quad < LANES / 4; quad++) {
        const uint32_t *const *v = w->vertex[quad];
        unsigned c = loc->u[quad * 4] & 0x7f;
        unsigned mode = op->op == OP_FLAT_B ? INTERP_FLAT : w->interp[c];
        uint32_t *out = &d.u[quad * 4];
        float a, b1, b2;

        if (!v[0]) {
            memset(out, 0, 16);
            continue;
        }
        switch (mode) {
        case INTERP_SMOOTH:
            a = bits_float(v[1][c]);
            b1 = bits_float(v[2][c]) - a;
            b2 = bits_float(v[3][c]) - a;
            for (int i = 0; i < 4; i++) {
                d.f[quad * 4 + i] = a + bi->f[quad * 4 + i] * b1 +
                                    bj->f[quad * 4 + i] * b2;
            }
            break;
        case INTERP_FLAT:
            for (int i = 0; i < 4; i++) {
                out[i] = v[0][c];
            }
            break;
        default:
            for (int i = 0; i < 4; i++) {
                int lane = quad * 4 + i;

                /* The triangle for a point is twice as large, see there */
                d.f[lane] = mode == INTERP_ONE ? 1 :
                            mode == INTERP_S ? bi->f[lane] * 2 :
                            mode == INTERP_T ? bj->f[lane] * 2 :
                            mode == INTERP_1_MINUS_T ? 1 - bj->f[lane] * 2 : 0;
            }
            break;
        }
    }
    if (is_float) {
        put_float(w, op->dst[0], op->dst_half, op->sat, &d, mask);
    } else {
        put_bits(w, op->dst[0], op->dst_half, &d, mask);
    }
}

static bool exec_cat2(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    Ir3Vec ta, tb, d;
    const Ir3Vec *a, *b;

#define SOURCES(as) do { \
        a = get_src(w, &op->src[0], as, &ta); \
        b = get_src(w, &op->src[1], as, &tb); \
    } while (0)
#define CASE(name, as, field, expr) \
    case name: \
        SOURCES(as); \
        FOR_LANES(i) { \
            d.field[i] = expr; \
        } \
        break;
#define A_F                     a->f[i]
#define B_F                     b->f[i]
#define A_U                     a->u[i]
#define B_U                     b->u[i]
#define A_S                     a->i[i]
#define B_S                     b->i[i]

    switch (op->op) {
    CASE(OP_ADD_F, AS_F, f, A_F + B_F)
    CASE(OP_MIN_F, AS_F, f, A_F < B_F || B_F != B_F ? A_F : B_F)
    CASE(OP_MAX_F, AS_F, f, A_F > B_F || B_F != B_F ? A_F : B_F)
    CASE(OP_MUL_F, AS_F, f, A_F * B_F)
    CASE(OP_SIGN_F, AS_F, f, A_F > 0 ? 1 : A_F < 0 ? -1 : 0)
    CASE(OP_ABSNEG_F, AS_F, f, A_F)
    CASE(OP_FLOOR_F, AS_F, f, floorf(A_F))
    CASE(OP_CEIL_F, AS_F, f, ceilf(A_F))
    CASE(OP_RNDNE_F, AS_F, f, rintf(A_F))
    CASE(OP_RNDAZ_F, AS_F, f, roundf(A_F))
    CASE(OP_TRUNC_F, AS_F, f, truncf(A_F))
    default:
        goto integer;
    }
    put_float(w, op->dst[0], op->dst_half, op->sat, &d, mask);
    return true;

integer:
    switch (op->op) {
    case OP_CMPS_F:
        SOURCES(AS_F);
        COMPARE(float, f);
        break;
    case OP_CMPS_U:
        SOURCES(AS_U);
        COMPARE(uint32_t, u);
        break;
    case OP_CMPS_S:
        SOURCES(AS_S);
        COMPARE(int32_t, i);
        break;
    CASE(OP_ADD_U, AS_U, u, A_U + B_U)
    CASE(OP_ADD_S, AS_S, u, A_U + B_U)
    CASE(OP_SUB_U, AS_U, u, A_U - B_U)
    CASE(OP_SUB_S, AS_S, u, A_U - B_U)
    CASE(OP_MIN_U, AS_U, u, MIN(A_U, B_U))
    CASE(OP_MIN_S, AS_S, i, MIN(A_S, B_S))
    CASE(OP_MAX_U, AS_U, u, MAX(A_U, B_U))
    CASE(OP_MAX_S, AS_S, i, MAX(A_S, B_S))
    CASE(OP_ABSNEG_S, AS_S, i, A_S)
    CASE(OP_AND_B, AS_B, u, A_U & B_U)
    CASE(OP_OR_B, AS_B, u, A_U | B_U)
    CASE(OP_NOT_B, AS_B, u, ~A_U)
    CASE(OP_XOR_B, AS_B, u, A_U ^ B_U)
    CASE(OP_MUL_U24, AS_U, u, (A_U & 0xffffff) * (B_U & 0xffffff))
    CASE(OP_MUL_S24, AS_S, u, (uint32_t)((int32_t)(A_U << 8) >> 8) *
                              (uint32_t)((int32_t)(B_U << 8) >> 8))
    CASE(OP_MULL_U, AS_U, u, (A_U & 0xffff) * (B_U & 0xffff))
    CASE(OP_BFREV_B, AS_B, u, revbit32(A_U) >> (op->src[0].half ? 16 : 0))
    CASE(OP_CLZ_B, AS_B, i, A_U ? clz32(A_U) - (op->src[0].half ? 16 : 0) : -1)
    CASE(OP_CLZ_S, AS_S, i, A_S == 0 || A_S == -1 ? -1 :
                            clz32(A_S < 0 ? ~A_U : A_U) -
                            (op->src[0].half ? 16 : 0))
    CASE(OP_SHL_B, AS_B, u, A_U << (B_U & 31))
    CASE(OP_SHR_B, AS_B, u, A_U >> (B_U & 31))
    CASE(OP_MGEN_B, AS_B, u, ((1u << (A_U & 31)) - 1) << (B_U & 31))
    CASE(OP_GETBIT_B, AS_B, u, A_U >> (B_U & 31) & 1)
    CASE(OP_CBITS_B, AS_B, u, ctpop32(A_U))
    case OP_ASHR_B:
        a = get_src(w, &op->src[0], AS_S, &ta);
        b = get_src(w, &op->src[1], AS_U, &tb);
        FOR_LANES(i) {
            d.i[i] = A_S >> (B_U & 31);
        }
        break;
    case OP_BARY_F:
    case OP_FLAT_B:
        exec_bary(w, op, mask);
        return true;
    default:
        return false;
    }
    put_bits(w, op->dst[0], op->dst_half, &d, mask);
    return true;
}

static bool exec_cat3(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    Ir3Vec ta, tb, tc, d;
    const Ir3Vec *a, *b, *c;

#undef SOURCES
#define SOURCES(as) do { \
        a = get_src(w, &op->src[0], as, &ta); \
        b = get_src(w, &op->src[1], as, &tb); \
        c = get_src(w, &op->src[2], as, &tc); \
    } while (0)
#define C_U                     c->u[i]
#define C_S                     c->i[i]

    switch (op->op) {
    case OP_MAD_F16:
    case OP_MAD_F32:
        SOURCES(AS_F);
        FOR_LANES(i) {
            d.f[i] = a->f[i] * b->f[i] + c->f[i];
        }
        put_float(w, op->dst[0], op->dst_half, op->sat, &d, mask);
        return true;
    CASE(OP_MAD_U16, AS_U, u, A_U * B_U + C_U)
    CASE(OP_MAD_S16, AS_S, u, A_U * B_U + C_U)
    CASE(OP_MADSH_U16, AS_U, u, ((A_U & 0xffff) * (B_U & 0xffff) << 16) + C_U)
    CASE(OP_MADSH_M16, AS_U, u, ((A_U >> 16) * (B_U & 0xffff) << 16) + C_U)
    CASE(OP_MAD_U24, AS_U, u, (A_U & 0xffffff) * (B_U & 0xffffff) + C_U)
    CASE(OP_MAD_S24, AS_S, u, (uint32_t)((int32_t)(A_U << 8) >> 8) *
                              (uint32_t)((int32_t)(B_U << 8) >> 8) + C_U)
    CASE(OP_SEL_B16, AS_U, u, B_U ? A_U : C_U)
    CASE(OP_SEL_B32, AS_U, u, B_U ? A_U : C_U)
    CASE(OP_SAD_S32, AS_S, u, (A_S > B_S ? A_U - B_U : B_U - A_U) + C_U)
    CASE(OP_SHRM, AS_B, u, B_U >> (A_U & 31) & C_U)
    CASE(OP_SHLM, AS_B, u, B_U << (A_U & 31) & C_U)
    CASE(OP_SHRG, AS_B, u, B_U >> (A_U & 31) | C_U)
    CASE(OP_SHLG, AS_B, u, B_U << (A_U & 31) | C_U)
    CASE(OP_ANDG, AS_B, u, (B_U & A_U) | C_U)
    default:
        return false;
    }
    put_bits(w, op->dst[0], op->dst_half, &d, mask);
    return true;
}

static bool exec_cat4(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    Ir3Vec ta, d;
    const Ir3Vec *a = get_src(w, &op->src[0], AS_F, &ta);

#define UNARY(name, expr) \
    case name: \
        FOR_LANES(i) { \
            d.f[i] = expr; \
        } \
        break;

    switch (op->op) {
    UNARY(OP_RCP, 1 / A_F)
    UNARY(OP_RSQ, 1 / sqrtf(A_F))
    UNARY(OP_HRSQ, 1 / sqrtf(A_F))
    UNARY(OP_LOG2, log2f(A_F))
    UNARY(OP_HLOG2, log2f(A_F))
    UNARY(OP_EXP2, exp2f(A_F))
    UNARY(OP_HEXP2, exp2f(A_F))
    UNARY(OP_SIN, sinf(A_F))
    UNARY(OP_COS, cosf(A_F))
    UNARY(OP_SQRT, sqrtf(A_F))
    default:
        return false;
    }
    put_float(w, op->dst[0], op->dst_half, op->sat, &d, mask);
    return true;
}

static uint64_t bindless_address(QcomAdreno3d *g, unsigned set, unsigned index)
{
    const uint32_t *regs = &g->gpu->regs[REG_SP_GFX_BINDLESS_BASE +
                                         MIN(set, 7) * 2];

    return ((regs[0] & ~0x3fU) | (uint64_t)(regs[1] & 0x1ffff) << 32) +
           index * 64ULL;
}

/* Descriptors which are not in the state, for one instruction */
typedef struct Bindless {
    unsigned num;
    uint64_t addr[8];
    uint32_t data[8][TEXTURE_DWORDS];
} Bindless;

static const uint32_t *get_bindless(QcomAdreno3d *g, Bindless *b,
                                    uint64_t addr)
{
    unsigned n;

    for (n = 0; n < b->num; n++) {
        if (b->addr[n] == addr) {
            return b->data[n];
        }
    }
    if (n == ARRAY_SIZE(b->addr)) {
        n = 0;
    } else {
        b->num++;
    }
    b->addr[n] = addr;
    qcom_adreno_read(g, addr, b->data[n], sizeof(b->data[n]));
    for (int i = 0; i < TEXTURE_DWORDS; i++) {
        b->data[n][i] = le32_to_cpu(b->data[n][i]);
    }
    return b->data[n];
}

/* Find the descriptors of the texture and the sampler of each lane */
static void get_descriptors(QcomAdreno3d *g, const Ir3Wave *w, uint64_t v,
                            AdrenoTexArgs *t, Bindless *b)
{
    unsigned base = extract64(v, 47, 1) | extract64(v, 19, 2) << 1;
    unsigned samp = extract64(v, 21, 4), tex = extract64(v, 25, 7);
    unsigned mode = extract64(v, 29, 3), src3 = extract64(v, 21, 8);
    bool indirect = false, bindless = false, a1 = false;
    uint32_t index[2][LANES];

    if (extract64(v, 51, 1)) {
        indirect = mode < 6;
        bindless = mode != 0 && mode != 4;
        a1 = mode == 1 || mode == 3 || mode == 7;
        if (!indirect) {
            samp = src3 & 0xf;
            tex = src3 >> 4;
        }
    }
    if (indirect) {
        qcom_adreno_ir3_get_uint(w, src3, true, index[0]);
        qcom_adreno_ir3_get_uint(w, src3 + 1, true, index[1]);
    }
    FOR_LANES(i) {
        if (!t->mask[i]) {
            continue;
        }
        if (indirect) {
            tex = index[0][i];
            samp = index[1][i];
        }
        if (a1) {
            tex = w->r[REG_A1].u[i];
        }
        if (bindless) {
            t->texture[i] = get_bindless(g, b, bindless_address(g, base, tex));
            t->sampler[i] = get_bindless(g, b,
                                         bindless_address(g, base, samp));
        } else {
            t->texture[i] = &g->textures[w->stage][tex % NUM_TEXTURES *
                                                     TEXTURE_DWORDS];
            t->sampler[i] = &g->samplers[w->stage][samp % NUM_SAMPLERS *
                                                     SAMPLER_DWORDS];
        }
    }
}

static void get_arg(const Ir3Wave *w, unsigned reg, bool half, Ir3As as,
                    Ir3Vec *v)
{
    Ir3Src s = { .kind = SRC_GPR, .half = half, .reg = reg };
    const Ir3Vec *r = get_src(w, &s, as, v);

    if (r != v) {
        memcpy(v, r, sizeof(*v));
    }
}

static void exec_derivative(Ir3Wave *w, const Ir3Op *op, const uint32_t *mask)
{
    bool half = !(op->raw & 1);
    unsigned src = extract64(op->raw, 1, 8);
    unsigned wrmask = extract64(op->raw, 40, 4);
    bool is_x = (op->op == OP_DSX || op->op == OP_DSXPP) != w->swap_axes;
    Ir3Vec d[4];

    for (int c = 0; c < 4; c++) {
        Ir3Vec s;

        if (!(wrmask & BIT(c))) {
            continue;
        }
        get_arg(w, src + c, half, AS_F, &s);
        for (int i = 0; i < LANES; i += 4) {
            if (is_x) {
                d[c].f[i] = d[c].f[i + 1] = s.f[i + 1] - s.f[i];
                d[c].f[i + 2] = d[c].f[i + 3] = s.f[i + 3] - s.f[i + 2];
            } else {
                d[c].f[i] = d[c].f[i + 2] = s.f[i + 2] - s.f[i];
                d[c].f[i + 1] = d[c].f[i + 3] = s.f[i + 3] - s.f[i + 1];
            }
        }
    }
    for (int c = 0; c < 4; c++) {
        if (wrmask & BIT(c)) {
            put_float(w, op->dst[0] + c, op->dst_half, false, &d[c], mask);
        }
    }
}

static bool exec_cat5(QcomAdreno3d *g, Ir3Wave *w, const Ir3Op *op,
                      const uint32_t *mask)
{
    uint64_t v = op->raw;
    bool half = !(v & 1);
    unsigned src1 = extract64(v, 1, 8), src2 = extract64(v, 9, 8);
    unsigned wrmask = extract64(v, 40, 4);
    bool is_int = false;
    Ir3As as = AS_F;
    unsigned coords;
    AdrenoTexArgs t;
    Bindless bindless;

    t.lod_mode = LOD_IMPLICIT;
    t.op = TEX_SAMPLE;
    switch (op->op) {
    case OP_DSX:
    case OP_DSY:
    case OP_DSXPP:
    case OP_DSYPP:
        exec_derivative(w, op, mask);
        return true;
    case OP_ISAM:
    case OP_ISAMM:
        t.op = TEX_FETCH;
        t.lod_mode = LOD_ZERO;
        is_int = true;
        break;
    case OP_ISAML:
        t.op = TEX_FETCH;
        t.lod_mode = LOD_EXPLICIT;
        is_int = true;
        break;
    case OP_SAM:
        break;
    case OP_SAMB:
        t.lod_mode = LOD_BIAS;
        break;
    case OP_SAML:
        t.lod_mode = LOD_EXPLICIT;
        break;
    case OP_SAMGQ:
        t.lod_mode = LOD_GRADIENT;
        break;
    case OP_GETLOD:
        t.op = TEX_LOD;
        break;
    case OP_GETSIZE:
    case OP_GETBUF:
        t.op = TEX_SIZE;
        t.lod_mode = LOD_ZERO;
        break;
    case OP_GATHER4R ... OP_GATHER4A:
        t.op = TEX_GATHER;
        t.lod_mode = LOD_ZERO;
        t.component = op->op - OP_GATHER4R;
        break;
    default:
        return false;
    }
    if (w->stage != STAGE_FS && t.lod_mode == LOD_IMPLICIT) {
        t.lod_mode = LOD_ZERO;
    }
    if (is_int) {
        as = AS_S;
    }
    t.is_3d = extract64(v, 48, 1);
    t.is_array = extract64(v, 49, 1);
    t.is_shadow = extract64(v, 50, 1);
    coords = t.is_3d ? 3 : 2;

    /* Lanes which do not take part get results which they do not use */
    FOR_LANES(i) {
        t.mask[i] = mask ? mask[i] : w->live[i];
    }
    bindless.num = 0;
    get_descriptors(g, w, v, &t, &bindless);

    if (t.op == TEX_SIZE) {
        if (op->op == OP_GETBUF) {
            memset(&t.lod, 0, sizeof(t.lod));
        } else {
            get_arg(w, src1, half, AS_U, &t.lod);
        }
    } else {
        unsigned next = src1 + coords;

        for (int c = 0; c < coords; c++) {
            get_arg(w, src1 + c, half, as, &t.coord[c]);
        }
        if (t.is_shadow) {
            get_arg(w, next++, half, AS_F, &t.ref);
        }
        if (t.is_array) {
            get_arg(w, next++, half, as, &t.layer);
        }
        if (extract64(v, 53, 1)) {
            Ir3Vec p;

            get_arg(w, next++, half, AS_F, &p);
            for (int c = 0; c < coords; c++) {
                FOR_LANES(i) {
                    t.coord[c].f[i] /= p.f[i];
                }
            }
        }
        if (op->op == OP_ISAMM) {
            get_arg(w, next++, half, AS_U, &t.sample);
        } else if (is_int) {
            memset(&t.sample, 0, sizeof(t.sample));
        }
        if (t.lod_mode == LOD_GRADIENT) {
            for (int c = 0; c < 4; c++) {
                get_arg(w, src1 + 4 + c, half, AS_F, &t.grad[c]);
            }
        }
        next = src2;
        memset(t.offset, 0, sizeof(t.offset));
        if (extract64(v, 52, 1)) {
            get_arg(w, next, half, AS_S, &t.offset[0]);
            get_arg(w, next + 1, half, AS_S, &t.offset[1]);
            next += coords;
        }
        if (t.lod_mode == LOD_BIAS || t.lod_mode == LOD_EXPLICIT) {
            get_arg(w, next, half, as, &t.lod);
        }
    }
    qcom_adreno_texture(g, &t);

    for (int c = 0; c < 4; c++) {
        if (!(wrmask & BIT(c))) {
            continue;
        }
        if (type_is_float(op->type[1])) {
            put_float(w, op->dst[0] + c, op->dst_half, false, &t.result[c],
                      mask);
        } else {
            put_bits(w, op->dst[0] + c, op->dst_half, &t.result[c], mask);
        }
    }
    return true;
}

static void load_const(QcomAdreno3d *g, Ir3Wave *w, const Ir3Op *op,
                       const uint32_t *mask)
{
    uint64_t v = op->raw;
    unsigned mode = extract64(v, 6, 2), set = extract64(v, 1, 3);
    unsigned num = extract64(v, 12, 2) + 1;
    bool bindless = extract64(v, 8, 1);
    Ir3Vec offset, ubo, d[4];
    uint64_t base = 0;
    uint32_t size = 0, last = UINT32_MAX;

    if (extract64(v, 23, 1)) {
        FOR_LANES(i) {
            offset.u[i] = extract64(v, 24, 8);
        }
    } else {
        get_arg(w, extract64(v, 24, 8), false, AS_U, &offset);
    }
    if (mode == 0) {
        FOR_LANES(i) {
            ubo.u[i] = extract64(v, 41, 8);
        }
    } else {
        get_arg(w, extract64(v, 41, 8), false, AS_U, &ubo);
    }
    FOR_LANES(i) {
        if (!(mask ? mask[i] : w->live[i])) {
            for (int c = 0; c < 4; c++) {
                d[c].u[i] = 0;
            }
            continue;
        }
        if (ubo.u[i] != last) {
            uint64_t entry = 0;

            last = ubo.u[i];
            if (bindless) {
                uint64_t addr = bindless_address(g, set, last);

                entry = adreno_ldl(g, addr) |
                        (uint64_t)adreno_ldl(g, addr + 4) << 32;
            } else if (last < NUM_UBOS) {
                entry = g->ubos[w->stage][last];
            }
            base = extract64(entry, 0, 49);
            size = extract64(entry, 49, 15);
        }
        if (op->op == OP_LDC_K) {
            unsigned dst = w->r[REG_A1].u[i];

            num = extract64(v, 32, 8) + 1;
            for (unsigned n = 0; n < num * 4; n++) {
                if (dst + n < NUM_CONSTS * 4) {
                    w->consts[dst + n] = offset.u[i] + n / 4 < size ?
                        adreno_ldl(g, base + offset.u[i] * 16ULL + n * 4) : 0;
                }
            }
            return;
        }
        for (int c = 0; c < num; c++) {
            uint64_t component = offset.u[i] * 4ULL + extract64(v, 9, 2) + c;

            d[c].u[i] = component < size * 4ULL ?
                        adreno_ldl(g, base + component * 4) : 0;
        }
    }
    if (op->op == OP_LDC) {
        for (int c = 0; c < num; c++) {
            put_bits(w, op->dst[0] + c, op->dst_half, &d[c], mask);
        }
    }
}

static bool exec_cat6(QcomAdreno3d *g, Ir3Wave *w, const Ir3Op *op,
                      const uint32_t *mask)
{
    uint64_t v = op->raw;

    switch (op->op) {
    case OP_LDC:
    case OP_LDC_K:
        load_const(g, w, op, mask);
        return true;
    case OP_LDLV:
        for (int c = 0; c < MIN(extract64(v, 24, 8), 4); c++) {
            unsigned loc = (extract64(v, 1, 13) + c) & 0x7f;
            Ir3Vec d;

            FOR_LANES(i) {
                d.u[i] = w->vertex[i / 4][0] ? w->vertex[i / 4][0][loc] : 0;
            }
            put_bits(w, op->dst[0] + c, op->dst_half, &d, mask);
        }
        return true;
    case OP_STC:
        for (int c = 0; c < extract64(v, 24, 3); c++) {
            unsigned dst = extract64(v, 32, 8) + c;

            FOR_LANES(i) {
                if (mask ? mask[i] : w->live[i]) {
                    w->consts[dst] = w->r[(extract64(v, 1, 8) + c) &
                                          0xff].u[i];
                    break;
                }
            }
        }
        return true;
    default:
        return false;
    }
}

/* Lanes which take a branch */
static void branch_condition(const Ir3Wave *w, const Ir3Op *op,
                             const uint32_t *active, uint32_t *taken)
{
    const uint32_t *p0 = w->r[op->src[0].reg].u;
    const uint32_t *p1 = w->r[op->src[1].reg].u;
    bool inv0 = op->src[0].neg, inv1 = op->src[1].neg;
    uint32_t any = 0, all = UINT32_MAX;

    FOR_LANES(i) {
        uint32_t a = -(uint32_t)(!!p0[i] != inv0);
        uint32_t b = -(uint32_t)(!!p1[i] != inv1);

        any |= a & active[i];
        all &= a | ~active[i];
        taken[i] = op->cond == BR_AO ? a | b : op->cond == BR_AA ? a & b : a;
    }
    if (op->cond == BR_ANY || op->cond == BR_ALL) {
        FOR_LANES(i) {
            taken[i] = op->cond == BR_ANY ? any : all;
        }
    }
}

#define MAX_STEPS               1000000
#define MAX_CALLS               8

void qcom_adreno_ir3_run(QcomAdreno3d *g, const Ir3Shader *shader, Ir3Wave *w)
{
    uint32_t active[LANES], next[LANES];
    uint32_t stack[MAX_CALLS];
    unsigned depth = 0;
    const uint32_t *mask = NULL;        /* NULL: all lanes do the same */
    uint32_t pc = 0;
    bool joined = false;

    memcpy(active, w->live, sizeof(active));
    for (unsigned step = 0; step < MAX_STEPS; step++) {
        const Ir3Op *op = &shader->ops[pc];
        uint32_t taken[LANES], target;
        bool known = true, change = false;

        if (mask && op->join && !joined) {
            /* Others may wait here */
            FOR_LANES(i) {
                next[i] = active[i] ? pc : next[i];
            }
            change = true;
        } else {
            target = ++pc;
            switch (op->op >> 7) {
            case 0:
                switch (op->op) {
                case OP_JUMP:
                    target = op->target;
                    break;
                case OP_BRANCH:
                case OP_GETONE:
                case OP_GETLAST: {
                    uint32_t yes = 0, no = 0;

                    if (op->op == OP_BRANCH) {
                        branch_condition(w, op, active, taken);
                    } else {
                        int one = -1;

                        FOR_LANES(i) {
                            if (active[i] &&
                                (one < 0 || op->op == OP_GETLAST)) {
                                one = i;
                            }
                        }
                        FOR_LANES(i) {
                            taken[i] = i == one ? 0 : UINT32_MAX;
                        }
                    }
                    FOR_LANES(i) {
                        yes |= active[i] & taken[i];
                        no |= active[i] & ~taken[i];
                    }
                    if (!no) {
                        target = op->target;
                    } else if (yes) {
                        FOR_LANES(i) {
                            next[i] = !active[i] ? next[i] :
                                      taken[i] ? op->target : pc;
                        }
                        if (!mask) {
                            FOR_LANES(i) {
                                next[i] = active[i] ? next[i] : UINT32_MAX;
                            }
                        }
                        change = true;
                    }
                    break;
                }
                case OP_KILL:
                    branch_condition(w, op, active, taken);
                    FOR_LANES(i) {
                        w->killed[i] |= active[i] & taken[i];
                    }
                    break;
                case OP_CALL:
                    if (mask || depth == MAX_CALLS) {
                        known = false;
                        break;
                    }
                    stack[depth++] = pc;
                    target = op->target;
                    break;
                case OP_RET:
                    if (mask || !depth) {
                        known = false;
                        break;
                    }
                    target = stack[--depth];
                    break;
                case OP_END:
                    if (!mask) {
                        return;
                    }
                    target = UINT32_MAX;
                    break;
                default:
                    known = false;
                    break;
                }
                if (mask && !change && target != pc) {
                    FOR_LANES(i) {
                        next[i] = active[i] ? target : next[i];
                    }
                    change = true;
                }
                pc = target;
                break;
            case 1:
                if (op->op == OP_MOV || op->op == OP_MOV_MULTI) {
                    exec_mov(w, op, mask);
                } else {
                    known = false;
                }
                break;
            case 2:
                known = exec_cat2(w, op, mask);
                break;
            case 3:
                known = exec_cat3(w, op, mask);
                break;
            case 4:
                known = exec_cat4(w, op, mask);
                break;
            case 5:
                known = exec_cat5(g, w, op, mask);
                break;
            case 6:
                known = exec_cat6(g, w, op, mask);
                break;
            default:
                known = false;
                break;
            }
        }
        if (unlikely(!known)) {
            qemu_log_mask(LOG_UNIMP, "qcom-adreno: shader instruction 0x%016"
                          PRIx64 " in 0x%" PRIx64 "\n", op->raw, shader->base);
        }
        if (change) {
            uint32_t others = 0;

            pc = UINT32_MAX;
            FOR_LANES(i) {
                pc = MIN(pc, next[i]);
            }
            if (pc == UINT32_MAX) {
                return;
            }
            FOR_LANES(i) {
                active[i] = next[i] == pc ? UINT32_MAX : 0;
                others |= w->live[i] & ~active[i];
            }
            mask = others ? active : NULL;
        }
        /* Now the lanes which waited at this address are there */
        joined = change;
    }
    qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: endless shader at 0x%" PRIx64
                  "\n", shader->base);
}
