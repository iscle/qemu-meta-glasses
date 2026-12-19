/*
 * Qualcomm Adreno 600 series GPU: command processor (CP)
 *
 * The CP executes a stream of packets (PM4) from a ring buffer and from the
 * indirect buffers which it calls. Its microcode has no public description,
 * thus this implements the packets themselves. Their formats are documented in
 * Linux (drivers/gpu/drm/msm/registers/adreno/adreno_pm4.xml).
 *
 * There are packets to synchronise with other processors (accesses to memory
 * and registers, waiting, conditions, events with time stamps, interrupts), and
 * to draw and to copy images, which qcom_adreno_3d.c does. Results are complete
 * before the next packet, so there is nothing to wait for. Compute shaders are
 * missing. The CP changes to another ring buffer (preemption) only between the
 * buffers called from the ring, and then it only has state of its own to save.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "system/address-spaces.h"
#include "system/dma.h"
#include "qcom_adreno_internal.h"
#include "trace.h"

enum {
    CP_RB_BASE                  = 0x00800,
    CP_RB_CNTL                  = 0x00802,
    CP_RB_RPTR_ADDR             = 0x00804,
    CP_RB_RPTR                  = 0x00806,
    CP_RB_WPTR                  = 0x00807,
    CP_SQE_CNTL                 = 0x00808,
    /* Messages between the CP and the GMU, see cp_gmu_message() */
    CP_GMU_TO_CP                = 0x00810,
    CP_CP_TO_GMU                = 0x00811,
    CP_CP2GMU_STATUS            = 0x00812,
    CP_INTERRUPT_STATUS         = 0x00823,
    CP_PROTECT_STATUS           = 0x00824,
    CP_PROTECT_CNTL             = 0x0084f,
    CP_PROTECT_0                = 0x00850,
    CP_SCRATCH_0                = 0x00883,
    CP_CONTEXT_SWITCH_CNTL      = 0x008a0,
    CP_CONTEXT_SWITCH_SMMU_INFO = 0x008a1,
    CP_CONTEXT_SWITCH_RESTORE   = 0x008a3,
    CP_CRASH_SCRIPT_BASE        = 0x00900,
    CP_CRASH_DUMP_CNTL          = 0x00902,
    CP_CRASH_DUMP_STATUS        = 0x00903,
};

#define RB_CNTL_NO_UPDATE       BIT(27)

#define SWITCH_STOP             BIT(0)
/*
 * Withdrawal of a request, and whether that was in time. These are not in
 * Linux: the firmware of the GMU uses them.
 */
#define SWITCH_CANCEL           BIT(2)
#define SWITCH_CANCELLED        BIT(3)

#define CP2GMU_STATUS_NO_IFPC   BIT(0)
#define CP2GMU_STATUS_READY     BIT(2)

#define CP_INT_OPCODE_ERROR     BIT(0)
#define CP_INT_PROTECT_ERROR    BIT(4)

#define NUM_PROTECT             48
#define NUM_SCRATCH             8

/* The registers of the SMMU of the GPU follow those of the GPU */
#define GPU_SMMU_CB(n)          (0xa0000 + 0x8000 + (n) * 0x1000)
#define   SMMU_CB_TTBR0         0x020
#define   SMMU_CB_CONTEXTIDR    0x034
#define   SMMU_CB_TLBIALL       0x618
#define GPU_SMMU_NUM_CBS        8

/* Record of a preempted context, see struct a6xx_preempt_record in Linux */
enum {
    RECORD_MAGIC                = 0x00,
    RECORD_INFO                 = 0x04,
    RECORD_CNTL                 = 0x10,
    RECORD_RPTR                 = 0x14,
    RECORD_WPTR                 = 0x18,
    RECORD_RPTR_ADDR            = 0x20,
    RECORD_RBASE                = 0x28,
    /* Private to the CP, with a layout of this model */
    RECORD_PREAMBLE             = 0x1000,
    RECORD_POSTAMBLE            = 0x1010,
    RECORD_MARKER               = 0x1020,
    RECORD_PREDICATES           = 0x1024,
    RECORD_PROTECT              = 0x1028,
    RECORD_SCRATCH              = 0x1040,
};

#define RECORD_MAGIC_VALUE      0xae399d6e
/* Software clears this when there is no saved context */
#define RECORD_INFO_SAVED       1

/* Page table of the next context, see struct a7xx_cp_smmu_info in Linux */
enum {
    SMMU_INFO_MAGIC             = 0x00,
    SMMU_INFO_TTBR0             = 0x08,
    SMMU_INFO_CONTEXTIDR        = 0x14,
};

#define SMMU_INFO_MAGIC_VALUE   0x241350d5

/* Packets */
enum {
    CP_NOP                      = 0x10,
    CP_RECORD_PFP_TIMESTAMP     = 0x11,
    CP_WAIT_MEM_WRITES          = 0x12,
    CP_WAIT_FOR_ME              = 0x13,
    CP_WAIT_MEM_GTE             = 0x14,
    CP_SKIP_IB2_ENABLE_GLOBAL   = 0x1d,
    CP_REG_RMW                  = 0x21,
    CP_SKIP_IB2_ENABLE_LOCAL    = 0x23,
    CP_WAIT_FOR_IDLE            = 0x26,
    CP_DRAW_INDIRECT            = 0x28,
    CP_DRAW_INDX_INDIRECT       = 0x29,
    CP_DRAW_INDIRECT_MULTI      = 0x2a,
    CP_BLIT                     = 0x2c,
    CP_LOAD_STATE6_GEOM         = 0x32,
    CP_EXEC_CS                  = 0x33,
    CP_LOAD_STATE6_FRAG         = 0x34,
    CP_LOAD_STATE6              = 0x36,
    CP_INDIRECT_BUFFER_PFD      = 0x37,
    CP_DRAW_INDX_OFFSET         = 0x38,
    CP_REG_TEST                 = 0x39,
    CP_WAIT_REG_MEM             = 0x3c,
    CP_MEM_WRITE                = 0x3d,
    CP_REG_TO_MEM               = 0x3e,
    CP_INDIRECT_BUFFER          = 0x3f,
    CP_INTERRUPT                = 0x40,
    CP_EXEC_CS_INDIRECT         = 0x41,
    CP_MEM_TO_REG               = 0x42,
    CP_SET_DRAW_STATE           = 0x43,
    CP_COND_EXEC                = 0x44,
    CP_COND_WRITE5              = 0x45,
    CP_EVENT_WRITE              = 0x46,
    CP_COND_REG_EXEC            = 0x47,
    CP_ME_INIT                  = 0x48,
    CP_REG_TO_SCRATCH           = 0x4a,
    CP_SCRATCH_WRITE            = 0x4c,
    CP_SCRATCH_TO_REG           = 0x4d,
    CP_SMMU_TABLE_UPDATE        = 0x53,
    CP_SET_AMBLE                = 0x55,
    CP_SET_PSEUDO_REG           = 0x56,
    CP_INDIRECT_BUFFER_CHAIN    = 0x57,
    CP_CONTEXT_REG_BUNCH        = 0x5c,
    CP_SET_PROTECTED_MODE       = 0x5f,
    CP_WHERE_AM_I               = 0x62,
    CP_SET_MARKER               = 0x65,
    CP_CONTEXT_SWITCH_YIELD     = 0x6b,
    CP_REG_WRITE                = 0x6d,
    CP_REG_TO_MEM_OFFSET_REG    = 0x72,
    CP_MEM_TO_MEM               = 0x73,
    CP_REG_TO_MEM_OFFSET_MEM    = 0x74,
    CP_MEMCPY                   = 0x75,
};

enum {
    /* With an interrupt */
    EVENT_CACHE_FLUSH_TS        = 0x04,
    EVENT_WT_DONE_TS            = 0x08,
    EVENT_RB_DONE_TS            = 0x16,
    /* For the graphics pipeline */
    EVENT_ZPASS_DONE            = 0x15,
    EVENT_CCU_RESOLVE           = 0x1e,
    EVENT_VSC_BINNING_END       = 0x2d,
};

enum {
    POLL_REGISTER               = 0,
    POLL_MEMORY                 = 1,
    POLL_SCRATCH                = 2,
};

enum {
    MODE_PRED_TEST              = 1,
    MODE_REG_COMPARE            = 2,
    MODE_RENDER                 = 3,
    MODE_REG_COMPARE_IMM        = 4,
};

enum {
    MARKER_BYPASS               = 1,
    MARKER_BINNING              = 2,
    MARKER_GMEM                 = 4,
};

/* Group of commands: how to change it, and for which passes it is */
#define GROUP_DISABLE           BIT(17)
#define GROUP_DISABLE_ALL       BIT(18)
#define GROUP_BINNING           BIT(20)
#define GROUP_GMEM              BIT(21)
#define GROUP_SYSMEM            BIT(22)

/* Registers of the graphics pipeline which packets change */
enum {
    VSC_CHANNEL_VISIBILITY_0    = 0x00c38,
    RB_SAMPLE_COUNTER_CNTL      = 0x08891,
    RB_SAMPLE_COUNTER_BASE      = 0x08892,
    VFD_INDEX_OFFSET            = 0x0a00e,
    VFD_INSTANCE_START_OFFSET   = 0x0a00f,
};

#define NUM_VSC_CHANNELS        32
#define SAMPLE_COUNTER_COPY     BIT(1)

enum {
    AMBLE_PREAMBLE              = 0,
    AMBLE_KMD                   = 3,
};

/* Address of the record of the current context */
#define PSEUDO_REG_SAVE_ADDR    1

#define REG_MASK                0x3ffff
#define VA_MASK                 MAKE_64BIT_MASK(0, 49)

/* Packets before others get a chance to run */
#define CP_BURST                1024
/* How often a waiting CP looks again */
#define CP_POLL_NS              (50 * SCALE_US)

/* A packet can have 2^14 - 1 dwords. Only the ones with data need that much. */
#define CP_MAX_PAYLOAD          0x3fff

typedef enum {
    CP_DONE,
    CP_WAIT,
    CP_FAULT,
} CpResult;

static uint32_t cp_ldl(QcomAdrenoState *s, uint64_t addr)
{
    uint32_t value = 0;

    if (ldl_le_dma(&s->gpu_as, addr & VA_MASK, &value,
                   MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: read error at 0x%"
                      PRIx64 "\n", addr);
    }
    return value;
}

static uint64_t cp_ldq(QcomAdrenoState *s, uint64_t addr)
{
    return cp_ldl(s, addr) | (uint64_t)cp_ldl(s, addr + 4) << 32;
}

static void cp_stl(QcomAdrenoState *s, uint64_t addr, uint32_t value)
{
    trace_qcom_adreno_cp_write(addr, value);
    if (stl_le_dma(&s->gpu_as, addr & VA_MASK, value,
                   MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: write error at 0x%"
                      PRIx64 "\n", addr);
    }
}

static void cp_stq(QcomAdrenoState *s, uint64_t addr, uint64_t value)
{
    cp_stl(s, addr, value);
    cp_stl(s, addr + 4, value >> 32);
}

static uint32_t cp_rb_size(QcomAdrenoState *s)
{
    return 2U << MIN(s->regs[CP_RB_CNTL] & 0x3f, 24);
}

static uint64_t cp_reg64(QcomAdrenoState *s, uint32_t reg)
{
    return s->regs[reg] | (uint64_t)s->regs[reg + 1] << 32;
}

static void cp_fault(QcomAdrenoState *s, uint32_t bits)
{
    s->cp.running = false;
    s->regs[CP_INTERRUPT_STATUS] |= bits;
    qcom_adreno_raise(s, RBBM_INT_CP_HW_ERROR);
}

/* Check the access of unprivileged commands to a register */
static bool cp_reg_allowed(QcomAdrenoState *s, uint32_t reg, bool write)
{
    if (!s->cp.protect || !(s->regs[CP_PROTECT_CNTL] & 1)) {
        return true;
    }
    for (int i = 0; i < NUM_PROTECT; i++) {
        uint32_t entry = s->regs[CP_PROTECT_0 + i];
        uint32_t first = entry & REG_MASK;

        if (entry && reg >= first &&
            reg - first <= extract32(entry, 18, 13) &&
            (write || extract32(entry, 31, 1))) {
            s->regs[CP_PROTECT_STATUS] = reg | (uint32_t)!write << 20;
            qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: commands may not "
                          "%s register 0x%05x\n", write ? "write" : "read",
                          reg);
            return false;
        }
    }
    return true;
}

static CpResult cp_reg_write(QcomAdrenoState *s, uint32_t reg, uint32_t value)
{
    reg &= REG_MASK;
    if (!cp_reg_allowed(s, reg, true)) {
        cp_fault(s, CP_INT_PROTECT_ERROR);
        return CP_FAULT;
    }
    qcom_adreno_reg_write(s, reg, value);
    return CP_DONE;
}

static uint32_t cp_reg_read(QcomAdrenoState *s, uint32_t reg)
{
    reg &= REG_MASK;
    return cp_reg_allowed(s, reg, false) ? qcom_adreno_reg_read(s, reg) : 0;
}

static bool cp_compare(uint32_t function, uint32_t value, uint32_t ref)
{
    bool is_signed = function & BIT(3);
    int cmp;

    if (is_signed) {
        cmp = (int32_t)value < (int32_t)ref ? -1 : value != ref;
    } else {
        cmp = value < ref ? -1 : value != ref;
    }
    switch (function & 7) {
    case 1:
        return cmp < 0;
    case 2:
        return cmp <= 0;
    case 3:
        return cmp == 0;
    case 4:
        return cmp != 0;
    case 5:
        return cmp >= 0;
    case 6:
        return cmp > 0;
    default:
        return true;
    }
}

/* Condition of CP_WAIT_REG_MEM and CP_COND_WRITE5 */
static bool cp_poll(QcomAdrenoState *s, const uint32_t *p)
{
    uint64_t addr = p[1] | (uint64_t)p[2] << 32;
    uint32_t value;

    switch (extract32(p[0], 4, 2)) {
    case POLL_REGISTER:
        value = cp_reg_read(s, addr);
        break;
    case POLL_MEMORY:
        value = cp_ldl(s, addr);
        break;
    case POLL_SCRATCH:
        value = s->regs[CP_SCRATCH_0 + (addr & (NUM_SCRATCH - 1))];
        break;
    default:
        return true;
    }
    return cp_compare(p[0] & 0xf, value & p[4], p[3]);
}

static void cp_skip(QcomAdrenoState *s, uint32_t dwords)
{
    if (s->cp.level) {
        QcomAdrenoIb *ib = &s->cp.ib[s->cp.level - 1];

        dwords = MIN(dwords, ib->dwords);
        ib->addr += dwords * 4;
        ib->dwords -= dwords;
    } else {
        s->regs[CP_RB_RPTR] = (s->regs[CP_RB_RPTR] + dwords) &
                              (cp_rb_size(s) - 1);
    }
}

static void cp_reg_to_mem(QcomAdrenoState *s, uint32_t info, uint64_t addr)
{
    unsigned count = MAX(extract32(info, 18, 12), 1);
    bool is_64bit = info & BIT(30);
    bool accumulate = info & BIT(31);

    if (is_64bit) {
        /* The count is the one of registers */
        for (unsigned i = 0; i < DIV_ROUND_UP(count, 2); i++) {
            uint64_t value = cp_reg_read(s, info + i * 2) |
                             (uint64_t)cp_reg_read(s, info + i * 2 + 1) << 32;

            if (accumulate) {
                value += cp_ldq(s, addr + i * 8);
            }
            cp_stq(s, addr + i * 8, value);
        }
        return;
    }
    for (unsigned i = 0; i < count; i++) {
        uint32_t value = cp_reg_read(s, info + i);

        if (accumulate) {
            value += cp_ldl(s, addr + i * 4);
        }
        cp_stl(s, addr + i * 4, value);
    }
}

static CpResult cp_mem_to_reg(QcomAdrenoState *s, const uint32_t *p)
{
    unsigned count = MAX(extract32(p[0], 19, 11), 1);
    uint64_t addr = p[1] | (uint64_t)p[2] << 32;
    bool one_reg = p[0] & BIT(18);
    bool shift = p[0] & BIT(30);

    for (unsigned i = 0; i < count; i++) {
        uint32_t value = cp_ldl(s, addr + i * 4);

        if (cp_reg_write(s, p[0] + (one_reg ? 0 : i),
                         shift ? value >> 2 : value) == CP_FAULT) {
            return CP_FAULT;
        }
    }
    return CP_DONE;
}

static void cp_mem_to_mem(QcomAdrenoState *s, const uint32_t *p,
                          unsigned count)
{
    uint64_t dst = p[1] | (uint64_t)p[2] << 32;
    bool is_64bit = p[0] & BIT(29);
    uint64_t sum = 0;

    for (unsigned i = 0; i < 3 && 5 + i * 2 <= count; i++) {
        uint64_t src = p[3 + i * 2] | (uint64_t)p[4 + i * 2] << 32;
        uint64_t value = is_64bit ? cp_ldq(s, src) : cp_ldl(s, src);

        sum += p[0] & BIT(i) ? -value : value;
    }
    if (is_64bit) {
        cp_stq(s, dst, sum);
    } else {
        cp_stl(s, dst, sum);
    }
}

static CpResult cp_reg_rmw(QcomAdrenoState *s, const uint32_t *p)
{
    uint32_t value = cp_reg_read(s, p[0]);
    uint32_t src0 = p[0] & BIT(31) ? cp_reg_read(s, p[1]) : p[1];
    uint32_t src1 = p[0] & BIT(30) ? cp_reg_read(s, p[2]) : p[2];

    value = rol32(value & src0, extract32(p[0], 24, 5));
    value = p[0] & BIT(29) ? value + src1 : value | src1;
    return cp_reg_write(s, p[0], value);
}

static void cp_event_write(QcomAdrenoState *s, const uint32_t *p,
                           unsigned count)
{
    uint32_t irq = 0;

    switch (p[0] & 0xff) {
    case EVENT_CCU_RESOLVE:
        qcom_adreno_resolve(s->gfx);
        break;
    case EVENT_ZPASS_DONE:
        if (s->regs[RB_SAMPLE_COUNTER_CNTL] & SAMPLE_COUNTER_COPY) {
            cp_stq(s, cp_reg64(s, RB_SAMPLE_COUNTER_BASE),
                   qcom_adreno_sample_count(s->gfx));
        }
        break;
    case EVENT_VSC_BINNING_END:
        /* Every bin draws everything, thus has something to draw */
        for (int i = 0; i < NUM_VSC_CHANNELS; i++) {
            s->regs[VSC_CHANNEL_VISIBILITY_0 + i] = UINT32_MAX;
        }
        break;
    }
    if (count >= 4) {
        cp_stl(s, p[1] | (uint64_t)p[2] << 32, p[3]);
    }
    if (!(p[0] & BIT(31))) {
        return;
    }
    switch (p[0] & 0xff) {
    case EVENT_CACHE_FLUSH_TS:
        irq = RBBM_INT_CACHE_FLUSH_TS;
        break;
    case EVENT_WT_DONE_TS:
        irq = RBBM_INT_WT_DONE_TS;
        break;
    case EVENT_RB_DONE_TS:
        irq = RBBM_INT_RB_DONE_TS;
        break;
    }
    qcom_adreno_raise(s, irq);
}

static void cp_cond_reg_exec(QcomAdrenoState *s, const uint32_t *p,
                             unsigned count)
{
    uint32_t dwords = p[1];
    bool cond = true;

    switch (extract32(p[0], 28, 4)) {
    case MODE_PRED_TEST:
        cond = extract32(s->cp.predicates, extract32(p[0], 18, 5), 1);
        break;
    case MODE_REG_COMPARE:
        cond = cp_reg_read(s, p[0]) == cp_reg_read(s, p[1]);
        dwords = p[2];
        break;
    case MODE_RENDER:
        cond = (p[0] & BIT(25) && s->cp.marker == MARKER_BINNING) ||
               (p[0] & BIT(26) && s->cp.marker == MARKER_GMEM) ||
               (p[0] & BIT(27) && s->cp.marker == MARKER_BYPASS);
        break;
    case MODE_REG_COMPARE_IMM:
        cond = cp_reg_read(s, p[0]) == p[1];
        dwords = p[2];
        break;
    }
    if (!cond) {
        cp_skip(s, extract32(dwords, 0, 24));
    }
}

static void cp_reg_test(QcomAdrenoState *s, const uint32_t *p, unsigned count)
{
    /* Only for registers, not for memory in the CP */
    uint32_t value = p[0] & BIT(18) ? 0 : cp_reg_read(s, p[0]);
    unsigned bit = extract32(p[0], 26, 5);

    if (p[0] & BIT(31) && count >= 3) {
        s->cp.predicates = (s->cp.predicates & ~p[1]) | (p[2] & p[1]);
        return;
    }
    s->cp.predicates = deposit32(s->cp.predicates, bit, 1,
                                 extract32(value, extract32(p[0], 20, 5), 1));
}

static void cp_smmu_table_update(QcomAdrenoState *s, const uint32_t *p)
{
    uint64_t cb = s->base + GPU_SMMU_CB(p[3]);

    qcom_adreno_unmap_all(s->gfx);
    if (p[3] >= GPU_SMMU_NUM_CBS) {
        return;
    }
    address_space_stl_le(&address_space_memory, cb + SMMU_CB_TTBR0, p[0],
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, cb + SMMU_CB_TTBR0 + 4, p[1],
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, cb + SMMU_CB_CONTEXTIDR, p[2],
                         MEMTXATTRS_UNSPECIFIED, NULL);
    address_space_stl_le(&address_space_memory, cb + SMMU_CB_TLBIALL, 0,
                         MEMTXATTRS_UNSPECIFIED, NULL);
}

static CpResult cp_call(QcomAdrenoState *s, const uint32_t *p, bool chain)
{
    uint64_t addr = p[0] | (uint64_t)p[1] << 32;
    uint32_t dwords = extract32(p[2], 0, 20);

    if (!dwords) {
        return CP_DONE;
    }
    if (chain && s->cp.level) {
        s->cp.level--;
    }
    if (s->cp.level == QCOM_ADRENO_MAX_IBS) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "qcom-adreno: too many nested buffers\n");
        cp_fault(s, CP_INT_OPCODE_ERROR);
        return CP_FAULT;
    }
    trace_qcom_adreno_cp_ib(s->cp.level, addr, dwords);
    s->cp.ib[s->cp.level].addr = addr;
    s->cp.ib[s->cp.level].dwords = dwords;
    s->cp.level++;
    return CP_DONE;
}

/*
 * Buffers to run at a change of the context. The other types are only for
 * changes in the middle of rendering.
 */
static void cp_set_amble(QcomAdrenoState *s, const uint32_t *p)
{
    QcomAdrenoIb ib = {
        .addr = p[0] | (uint64_t)p[1] << 32,
        .dwords = extract32(p[2], 0, 20),
    };

    switch (extract32(p[2], 20, 2)) {
    case AMBLE_PREAMBLE:
        s->cp.preamble = ib;
        break;
    case AMBLE_KMD:
        /* Not protected, thus only the kernel can have one */
        if (!s->cp.level) {
            s->cp.postamble = ib;
        }
        break;
    }
}

static void cp_set_draw_state(QcomAdrenoState *s, const uint32_t *p,
                              unsigned count)
{
    for (unsigned i = 0; i + 3 <= count; i += 3) {
        unsigned n = extract32(p[i], 24, 5);

        if (p[i] & GROUP_DISABLE_ALL) {
            s->cp.groups_pending = 0;
            continue;
        }
        s->cp.group[n].addr = p[i + 1] | (uint64_t)p[i + 2] << 32;
        s->cp.group[n].dwords = p[i] & GROUP_DISABLE ? 0 :
                                extract32(p[i], 0, 16);
        s->cp.group_flags[n] = p[i];
        s->cp.groups_pending = deposit32(s->cp.groups_pending, n, 1,
                                         !!s->cp.group[n].dwords);
    }
}

static bool cp_is_draw(unsigned op)
{
    return op == CP_DRAW_INDX_OFFSET || op == CP_DRAW_INDIRECT ||
           op == CP_DRAW_INDX_INDIRECT;
}

/* Get a group of commands which must run before a draw */
static bool cp_pending_group(QcomAdrenoState *s, unsigned *group)
{
    uint32_t pass = s->cp.marker == MARKER_BINNING ? GROUP_BINNING :
                    s->cp.marker == MARKER_GMEM ? GROUP_GMEM : GROUP_SYSMEM;

    for (uint32_t left = s->cp.groups_pending; left; left &= left - 1) {
        *group = ctz32(left);
        if (s->cp.group_flags[*group] & pass) {
            return true;
        }
    }
    return false;
}

static void cp_draw_indirect(QcomAdrenoState *s, unsigned op,
                             const uint32_t *p)
{
    bool indexed = op == CP_DRAW_INDX_INDIRECT;
    uint64_t base = p[1] | (uint64_t)p[2] << 32;
    uint64_t args = indexed ? p[4] | (uint64_t)p[5] << 32 : base;
    uint32_t count = cp_ldl(s, args), instances = cp_ldl(s, args + 4);
    uint32_t first = cp_ldl(s, args + 8);

    if (indexed) {
        s->regs[VFD_INDEX_OFFSET] = cp_ldl(s, args + 12);
        s->regs[VFD_INSTANCE_START_OFFSET] = cp_ldl(s, args + 16);
        qcom_adreno_draw(s->gfx, p[0], instances, count, first, base, p[3]);
    } else {
        s->regs[VFD_INDEX_OFFSET] = first;
        s->regs[VFD_INSTANCE_START_OFFSET] = cp_ldl(s, args + 12);
        qcom_adreno_draw(s->gfx, p[0], instances, count, 0, 0, 0);
    }
}

/* Fewest dwords with which a packet is usable */
static unsigned cp_min_count(unsigned op)
{
    switch (op) {
    case CP_WHERE_AM_I:
    case CP_SCRATCH_WRITE:
    case CP_COND_REG_EXEC:
        return 2;
    case CP_REG_RMW:
    case CP_INDIRECT_BUFFER:
    case CP_INDIRECT_BUFFER_PFD:
    case CP_INDIRECT_BUFFER_CHAIN:
    case CP_MEM_WRITE:
    case CP_REG_TO_MEM:
    case CP_MEM_TO_REG:
    case CP_REG_WRITE:
    case CP_CONTEXT_SWITCH_YIELD:
    case CP_SET_AMBLE:
    case CP_SET_DRAW_STATE:
    case CP_LOAD_STATE6:
    case CP_LOAD_STATE6_GEOM:
    case CP_LOAD_STATE6_FRAG:
    case CP_DRAW_INDX_OFFSET:
    case CP_DRAW_INDIRECT:
        return 3;
    case CP_WAIT_MEM_GTE:
    case CP_SMMU_TABLE_UPDATE:
    case CP_REG_TO_MEM_OFFSET_REG:
        return 4;
    case CP_WAIT_REG_MEM:
    case CP_MEM_TO_MEM:
    case CP_MEMCPY:
    case CP_REG_TO_MEM_OFFSET_MEM:
        return 5;
    case CP_COND_EXEC:
    case CP_DRAW_INDX_INDIRECT:
        return 6;
    case CP_COND_WRITE5:
        return 8;
    case CP_REG_TEST:
    case CP_INTERRUPT:
    case CP_EVENT_WRITE:
    case CP_REG_TO_SCRATCH:
    case CP_SCRATCH_TO_REG:
    case CP_SET_PROTECTED_MODE:
    case CP_SET_MARKER:
        return 1;
    default:
        return 0;
    }
}

static CpResult cp_execute(QcomAdrenoState *s, unsigned op, const uint32_t *p,
                           unsigned count)
{
    uint64_t addr;

    switch (op) {
    case CP_INDIRECT_BUFFER:
    case CP_INDIRECT_BUFFER_PFD:
        return cp_call(s, p, false);
    case CP_INDIRECT_BUFFER_CHAIN:
        return cp_call(s, p, true);
    case CP_WAIT_REG_MEM:
        return cp_poll(s, p) ? CP_DONE : CP_WAIT;
    case CP_WAIT_MEM_GTE:
        addr = p[1] | (uint64_t)p[2] << 32;
        return (int32_t)(cp_ldl(s, addr) - p[3]) >= 0 ? CP_DONE : CP_WAIT;
    case CP_COND_WRITE5:
        if (cp_poll(s, p)) {
            addr = p[5] | (uint64_t)p[6] << 32;
            if (p[0] & BIT(8)) {
                cp_stl(s, addr, p[7]);
            } else {
                return cp_reg_write(s, addr, p[7]);
            }
        }
        break;
    case CP_MEM_WRITE:
        addr = p[0] | (uint64_t)p[1] << 32;
        for (unsigned i = 2; i < count; i++) {
            cp_stl(s, addr + (i - 2) * 4, p[i]);
        }
        break;
    case CP_REG_TO_MEM:
        cp_reg_to_mem(s, p[0], p[1] | (uint64_t)p[2] << 32);
        break;
    case CP_REG_TO_MEM_OFFSET_REG:
        addr = p[1] | (uint64_t)p[2] << 32;
        addr += p[3] & BIT(19) ?
                s->regs[CP_SCRATCH_0 + (p[3] & (NUM_SCRATCH - 1))] :
                cp_reg_read(s, p[3]);
        cp_reg_to_mem(s, p[0], addr);
        break;
    case CP_REG_TO_MEM_OFFSET_MEM:
        addr = p[1] | (uint64_t)p[2] << 32;
        cp_reg_to_mem(s, p[0],
                      addr + cp_ldl(s, p[3] | (uint64_t)p[4] << 32));
        break;
    case CP_MEM_TO_REG:
        return cp_mem_to_reg(s, p);
    case CP_MEM_TO_MEM:
        cp_mem_to_mem(s, p, count);
        break;
    case CP_MEMCPY:
        for (uint32_t i = 0; i < p[0]; i++) {
            cp_stl(s, (p[3] | (uint64_t)p[4] << 32) + i * 4ULL,
                   cp_ldl(s, (p[1] | (uint64_t)p[2] << 32) + i * 4ULL));
        }
        break;
    case CP_REG_RMW:
        return cp_reg_rmw(s, p);
    case CP_REG_WRITE:
        return cp_reg_write(s, p[1], p[2]);
    case CP_CONTEXT_REG_BUNCH:
        for (unsigned i = 0; i + 1 < count; i += 2) {
            if (cp_reg_write(s, p[i], p[i + 1]) == CP_FAULT) {
                return CP_FAULT;
            }
        }
        break;
    case CP_REG_TO_SCRATCH:
        for (unsigned i = 0; i < extract32(p[0], 24, 3); i++) {
            s->regs[CP_SCRATCH_0 + ((extract32(p[0], 20, 3) + i) &
                                    (NUM_SCRATCH - 1))] =
                cp_reg_read(s, p[0] + i);
        }
        break;
    case CP_SCRATCH_TO_REG:
        for (unsigned i = 0; i < extract32(p[0], 24, 3); i++) {
            if (cp_reg_write(s, p[0] + i,
                             s->regs[CP_SCRATCH_0 +
                                     ((extract32(p[0], 20, 3) + i) &
                                      (NUM_SCRATCH - 1))]) == CP_FAULT) {
                return CP_FAULT;
            }
        }
        break;
    case CP_SCRATCH_WRITE:
        for (unsigned i = 1; i < count; i++) {
            s->regs[CP_SCRATCH_0 + ((extract32(p[0], 20, 3) + i - 1) &
                                    (NUM_SCRATCH - 1))] = p[i];
        }
        break;
    case CP_REG_TEST:
        cp_reg_test(s, p, count);
        break;
    case CP_COND_REG_EXEC:
        cp_cond_reg_exec(s, p, count);
        break;
    case CP_COND_EXEC:
        if (!cp_ldl(s, p[0] | (uint64_t)p[1] << 32) ||
            (int32_t)(cp_ldl(s, p[2] | (uint64_t)p[3] << 32) - p[4]) < 0) {
            cp_skip(s, p[5]);
        }
        break;
    case CP_EVENT_WRITE:
        cp_event_write(s, p, count);
        break;
    case CP_INTERRUPT:
        qcom_adreno_raise(s, (p[0] & BIT(31) ? RBBM_INT_CP_RB : 0) |
                             (p[0] & BIT(30) ? RBBM_INT_CP_IB1 : 0) |
                             (p[0] & BIT(29) ? RBBM_INT_CP_IB2 : 0));
        break;
    case CP_SET_PROTECTED_MODE:
        s->cp.protect = p[0] & 1;
        break;
    case CP_SET_MARKER:
        if (p[0] & BIT(8)) {
            /* Control of the power collapse between frames (IFPC) */
            s->regs[CP_CP2GMU_STATUS] =
                deposit32(s->regs[CP_CP2GMU_STATUS], 0, 1, p[0] & 1);
        } else {
            s->cp.marker = p[0] & 0xf;
        }
        break;
    case CP_SMMU_TABLE_UPDATE:
        cp_smmu_table_update(s, p);
        break;
    case CP_WHERE_AM_I:
        cp_stl(s, p[0] | (uint64_t)p[1] << 32, s->regs[CP_RB_RPTR]);
        break;
    case CP_CONTEXT_SWITCH_YIELD:
        addr = p[0] | (uint64_t)p[1] << 32;
        if (addr) {
            cp_stl(s, addr, p[2]);
        }
        s->cp.yield = !s->cp.level;
        break;
    case CP_SET_AMBLE:
        cp_set_amble(s, p);
        break;
    case CP_SET_PSEUDO_REG:
        for (unsigned i = 0; i + 3 <= count; i += 3) {
            if (extract32(p[i], 0, 11) == PSEUDO_REG_SAVE_ADDR) {
                s->cp.record = p[i + 1] | (uint64_t)p[i + 2] << 32;
            }
        }
        break;
    case CP_SET_DRAW_STATE:
        cp_set_draw_state(s, p, count);
        break;
    case CP_LOAD_STATE6:
    case CP_LOAD_STATE6_GEOM:
    case CP_LOAD_STATE6_FRAG:
        qcom_adreno_load_state(s->gfx, p, count);
        break;
    case CP_DRAW_INDX_OFFSET:
        if (count >= 7) {
            qcom_adreno_draw(s->gfx, p[0], p[1], p[2], p[3],
                             p[4] | (uint64_t)p[5] << 32, p[6]);
        } else {
            qcom_adreno_draw(s->gfx, p[0], p[1], p[2], 0, 0, 0);
        }
        break;
    case CP_DRAW_INDIRECT:
    case CP_DRAW_INDX_INDIRECT:
        cp_draw_indirect(s, op, p);
        break;
    case CP_BLIT:
        qcom_adreno_blit(s->gfx);
        break;
    case CP_DRAW_INDIRECT_MULTI:
    case CP_EXEC_CS:
    case CP_EXEC_CS_INDIRECT:
        qemu_log_mask(LOG_UNIMP, "qcom-adreno: packet 0x%02x\n", op);
        break;
    default:
        /* Everything happens in order, thus there is nothing to wait for */
        break;
    }
    return CP_DONE;
}

static uint32_t cp_fetch(QcomAdrenoState *s, unsigned index)
{
    if (s->cp.level) {
        return cp_ldl(s, s->cp.ib[s->cp.level - 1].addr + index * 4ULL);
    }
    index = (s->regs[CP_RB_RPTR] + index) & (cp_rb_size(s) - 1);
    return cp_ldl(s, cp_reg64(s, CP_RB_BASE) + index * 4ULL);
}

/* Get the parameters of a packet */
static void cp_fetch_payload(QcomAdrenoState *s, unsigned count)
{
    uint32_t *p = s->cp.payload;

    if (s->cp.level) {
        uint64_t addr = s->cp.ib[s->cp.level - 1].addr + 4;

        if (dma_memory_read(&s->gpu_as, addr & VA_MASK, p, count * 4,
                            MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: read error at 0x%"
                          PRIx64 "\n", addr);
            memset(p, 0, count * 4);
        }
        for (unsigned i = 0; i < count; i++) {
            p[i] = le32_to_cpu(p[i]);
        }
    } else {
        for (unsigned i = 0; i < count; i++) {
            p[i] = cp_fetch(s, i + 1);
        }
    }
}

static CpResult cp_packet(QcomAdrenoState *s)
{
    uint32_t available, header, count, op, reg;
    CpResult result = CP_DONE;
    unsigned level = s->cp.level;

    if (level) {
        available = s->cp.ib[level - 1].dwords;
    } else {
        available = (s->regs[CP_RB_WPTR] - s->regs[CP_RB_RPTR]) &
                    (cp_rb_size(s) - 1);
    }
    header = cp_fetch(s, 0);
    switch (header >> 28) {
    case 0:
    case 8:
        if (header == 0 || header >> 30 == 2) {
            cp_skip(s, 1);
            return CP_DONE;
        }
        break;
    case 4:
        count = header & 0x7f;
        if (count >= available) {
            break;
        }
        reg = extract32(header, 8, 18);
        cp_fetch_payload(s, count);
        trace_qcom_adreno_cp_regs(level, reg, count);
        cp_skip(s, count + 1);
        for (unsigned i = 0; i < count && result == CP_DONE; i++) {
            result = cp_reg_write(s, reg + i, s->cp.payload[i]);
        }
        return result;
    case 7:
        count = header & CP_MAX_PAYLOAD;
        op = extract32(header, 16, 7);
        if (count >= available || count < cp_min_count(op)) {
            break;
        }
        cp_fetch_payload(s, count);
        if (!s->cp.waiting) {
            trace_qcom_adreno_cp_packet(level, op, count,
                                        count ? s->cp.payload[0] : 0);
        }
        if (cp_is_draw(op)) {
            unsigned group;

            if (cp_pending_group(s, &group)) {
                QcomAdrenoIb *ib = &s->cp.group[group];
                uint32_t call[] = { ib->addr, ib->addr >> 32, ib->dwords };

                /* Come back to this packet after the commands of the group */
                s->cp.groups_pending &= ~BIT(group);
                return cp_call(s, call, false);
            }
        }
        if (op == CP_WAIT_REG_MEM || op == CP_WAIT_MEM_GTE) {
            result = cp_execute(s, op, s->cp.payload, count);
            if (result != CP_DONE) {
                return result;
            }
            cp_skip(s, count + 1);
            return CP_DONE;
        }
        /* Before the execution, which may go somewhere else */
        cp_skip(s, count + 1);
        return cp_execute(s, op, s->cp.payload, count);
    }
    qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: bad packet 0x%08x at level "
                  "%u, 0x%x dwords left\n", header, level, available);
    cp_fault(s, CP_INT_OPCODE_ERROR);
    return CP_FAULT;
}

bool qcom_adreno_cp_busy(QcomAdrenoState *s)
{
    return s->cp.running &&
           (s->cp.level || s->regs[CP_RB_RPTR] != s->regs[CP_RB_WPTR]);
}

static void cp_store_rptr(QcomAdrenoState *s)
{
    if (!(s->regs[CP_RB_CNTL] & RB_CNTL_NO_UPDATE)) {
        cp_stl(s, cp_reg64(s, CP_RB_RPTR_ADDR), s->regs[CP_RB_RPTR]);
    }
}

static void cp_save(QcomAdrenoState *s, uint64_t record)
{
    uint32_t *r = s->regs;

    cp_stl(s, record + RECORD_CNTL, r[CP_RB_CNTL]);
    cp_stl(s, record + RECORD_RPTR, r[CP_RB_RPTR]);
    cp_stl(s, record + RECORD_WPTR, r[CP_RB_WPTR]);
    cp_stq(s, record + RECORD_RPTR_ADDR, cp_reg64(s, CP_RB_RPTR_ADDR));
    cp_stq(s, record + RECORD_RBASE, cp_reg64(s, CP_RB_BASE));

    cp_stq(s, record + RECORD_PREAMBLE, s->cp.preamble.addr);
    cp_stl(s, record + RECORD_PREAMBLE + 8, s->cp.preamble.dwords);
    cp_stq(s, record + RECORD_POSTAMBLE, s->cp.postamble.addr);
    cp_stl(s, record + RECORD_POSTAMBLE + 8, s->cp.postamble.dwords);
    cp_stl(s, record + RECORD_MARKER, s->cp.marker);
    cp_stl(s, record + RECORD_PREDICATES, s->cp.predicates);
    cp_stl(s, record + RECORD_PROTECT, s->cp.protect);
    for (int i = 0; i < NUM_SCRATCH; i++) {
        cp_stl(s, record + RECORD_SCRATCH + i * 4, r[CP_SCRATCH_0 + i]);
    }
    cp_stl(s, record + RECORD_INFO, RECORD_INFO_SAVED);
}

static void cp_restore(QcomAdrenoState *s, uint64_t record)
{
    uint32_t *r = s->regs;

    r[CP_RB_CNTL] = cp_ldl(s, record + RECORD_CNTL);
    r[CP_RB_RPTR] = cp_ldl(s, record + RECORD_RPTR);
    r[CP_RB_WPTR] = cp_ldl(s, record + RECORD_WPTR);
    r[CP_RB_RPTR_ADDR] = cp_ldl(s, record + RECORD_RPTR_ADDR);
    r[CP_RB_RPTR_ADDR + 1] = cp_ldl(s, record + RECORD_RPTR_ADDR + 4);
    r[CP_RB_BASE] = cp_ldl(s, record + RECORD_RBASE);
    r[CP_RB_BASE + 1] = cp_ldl(s, record + RECORD_RBASE + 4);

    memset(&s->cp.preamble, 0, sizeof(s->cp.preamble));
    memset(&s->cp.postamble, 0, sizeof(s->cp.postamble));
    s->cp.marker = 0;
    s->cp.predicates = 0;
    if (cp_ldl(s, record + RECORD_INFO) != RECORD_INFO_SAVED) {
        return;
    }
    s->cp.preamble.addr = cp_ldq(s, record + RECORD_PREAMBLE);
    s->cp.preamble.dwords = cp_ldl(s, record + RECORD_PREAMBLE + 8);
    s->cp.postamble.addr = cp_ldq(s, record + RECORD_POSTAMBLE);
    s->cp.postamble.dwords = cp_ldl(s, record + RECORD_POSTAMBLE + 8);
    s->cp.marker = cp_ldl(s, record + RECORD_MARKER);
    s->cp.predicates = cp_ldl(s, record + RECORD_PREDICATES);
    s->cp.protect = cp_ldl(s, record + RECORD_PROTECT) & 1;
    for (int i = 0; i < NUM_SCRATCH; i++) {
        r[CP_SCRATCH_0 + i] = cp_ldl(s, record + RECORD_SCRATCH + i * 4);
    }
}

/* Go on with the context which software asked for */
static CpResult cp_switch(QcomAdrenoState *s)
{
    uint64_t next = cp_reg64(s, CP_CONTEXT_SWITCH_RESTORE);
    uint64_t smmu = cp_reg64(s, CP_CONTEXT_SWITCH_SMMU_INFO);

    if (!s->cp.leaving) {
        s->cp.leaving = true;
        s->cp.leaving_protect = s->cp.protect;
        if (s->cp.postamble.dwords) {
            s->cp.protect = false;
            s->cp.ib[0] = s->cp.postamble;
            s->cp.level = 1;
            return CP_DONE;
        }
    }
    s->cp.leaving = false;
    s->cp.preempt = false;
    s->cp.protect = s->cp.leaving_protect;

    if (cp_ldl(s, next + RECORD_MAGIC) != RECORD_MAGIC_VALUE) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-adreno: no context to restore at "
                      "0x%" PRIx64 "\n", next);
        cp_fault(s, CP_INT_OPCODE_ERROR);
        return CP_FAULT;
    }
    trace_qcom_adreno_cp_switch(s->cp.record, s->regs[CP_RB_RPTR], next);
    cp_store_rptr(s);
    if (s->cp.record) {
        cp_save(s, s->cp.record);
    }
    cp_restore(s, next);
    s->cp.record = next;
    if (smmu && cp_ldl(s, smmu + SMMU_INFO_MAGIC) == SMMU_INFO_MAGIC_VALUE) {
        uint32_t update[] = {
            cp_ldl(s, smmu + SMMU_INFO_TTBR0),
            cp_ldl(s, smmu + SMMU_INFO_TTBR0 + 4),
            cp_ldl(s, smmu + SMMU_INFO_CONTEXTIDR),
            0,
        };

        cp_smmu_table_update(s, update);
    }
    if (s->cp.preamble.dwords) {
        s->cp.ib[0] = s->cp.preamble;
        s->cp.level = 1;
    }
    s->regs[CP_CONTEXT_SWITCH_CNTL] &= ~(SWITCH_STOP | SWITCH_CANCEL);
    qcom_adreno_raise(s, RBBM_INT_CP_SW);
    return CP_DONE;
}

static void cp_switch_control(QcomAdrenoState *s, uint32_t value)
{
    uint32_t *cntl = &s->regs[CP_CONTEXT_SWITCH_CNTL];

    if (value & SWITCH_CANCEL) {
        if (s->cp.leaving) {
            /* Too late. The end of the change clears the bit. */
            return;
        }
        *cntl = value & ~(SWITCH_CANCEL | SWITCH_CANCELLED);
        if (s->cp.preempt) {
            s->cp.preempt = false;
            *cntl |= SWITCH_CANCELLED;
        }
    } else {
        *cntl = value & ~SWITCH_CANCELLED;
        if (value & SWITCH_STOP) {
            s->cp.preempt = true;
            qemu_bh_schedule(s->cp.bh);
        }
    }
}

static void cp_run(void *opaque)
{
    QcomAdrenoState *s = opaque;
    uint32_t rptr = s->regs[CP_RB_RPTR];
    bool switched = false;
    CpResult result = CP_DONE;

    for (int i = 0; i < CP_BURST && result == CP_DONE; i++) {
        while (s->cp.level && !s->cp.ib[s->cp.level - 1].dwords) {
            s->cp.level--;
        }
        if (s->cp.running && s->cp.preempt && !s->cp.level &&
            (s->cp.leaving || s->cp.yield || !qcom_adreno_cp_busy(s))) {
            result = cp_switch(s);
            switched = true;
            continue;
        }
        if (!qcom_adreno_cp_busy(s)) {
            break;
        }
        s->cp.yield = false;
        result = cp_packet(s);
        s->cp.waiting = result == CP_WAIT;
    }
    qcom_adreno_unmap_all(s->gfx);
    if (switched || rptr != s->regs[CP_RB_RPTR]) {
        cp_store_rptr(s);
    }
    if (result == CP_WAIT) {
        timer_mod(s->cp.timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + CP_POLL_NS);
    } else if (qcom_adreno_cp_busy(s) || (s->cp.running && s->cp.preempt)) {
        qemu_bh_schedule(s->cp.bh);
    }
}

/*
 * The CP and the GMU have a register each for messages to the other one. They
 * have a sequence number for the latest message, the number of the latest one
 * received, and the type of the message or of the one acknowledged.
 */
static void cp_gmu_message(QcomAdrenoState *s, uint32_t message)
{
    uint32_t *reply = &s->regs[CP_CP_TO_GMU];
    uint32_t number = extract32(message, 0, 4);

    if (number == extract32(*reply, 4, 4)) {
        return;
    }
    trace_qcom_adreno_cp_gmu_message(message, qcom_adreno_cp_busy(s));
    /* Nothing to save for a power collapse: the registers keep the state */
    *reply = extract32(message, 4, 4) | number << 4 |
             (qcom_adreno_cp_busy(s) ? 0xff : extract32(message, 8, 8)) << 8;
    qcom_adreno_raise(s, RBBM_INT_CP_GMU);
}

/*
 * Copy registers into memory for debugging. The script has a value or an
 * address, and a register with a count, each with 64 bits.
 */
static void cp_crash_dump(QcomAdrenoState *s)
{
    uint64_t script = cp_reg64(s, CP_CRASH_SCRIPT_BASE);

    for (int i = 0; i < 65536; i++, script += 16) {
        uint64_t value = cp_ldq(s, script);
        uint64_t info = cp_ldq(s, script + 8);
        uint32_t reg = extract64(info, 44, 20);
        uint32_t count = extract64(info, 0, 21);

        if (!value && !info) {
            break;
        }
        for (uint32_t j = 0; j < count && reg + j < ARRAY_SIZE(s->regs); j++) {
            if (info & BIT(21)) {
                qcom_adreno_reg_write(s, reg + j, value);
            } else {
                cp_stl(s, value + j * 4ULL, qcom_adreno_reg_read(s, reg + j));
            }
        }
    }
    s->regs[CP_CRASH_DUMP_STATUS] |= BIT(1);
}

void qcom_adreno_cp_reg_written(QcomAdrenoState *s, uint32_t reg,
                                uint32_t value)
{
    switch (reg) {
    case CP_RB_BASE:
        s->regs[CP_RB_RPTR] = 0;
        break;
    case CP_RB_WPTR:
        qemu_bh_schedule(s->cp.bh);
        break;
    case CP_SQE_CNTL:
        s->cp.running = value & 1;
        s->cp.level = 0;
        s->cp.waiting = false;
        if (s->cp.running) {
            /*
             * This is when the microcode has initialised itself. After a power
             * collapse between frames it goes on where it was: the GMU has
             * restored CP_CP_TO_GMU, with the number of the last message.
             */
            s->regs[CP_CP2GMU_STATUS] = CP2GMU_STATUS_READY;
            qemu_bh_schedule(s->cp.bh);
        }
        break;
    case CP_GMU_TO_CP:
        cp_gmu_message(s, value);
        break;
    case CP_CONTEXT_SWITCH_CNTL:
        cp_switch_control(s, value);
        break;
    case CP_CRASH_DUMP_CNTL:
        s->regs[CP_CRASH_DUMP_STATUS] = 0;
        if (value & 1) {
            cp_crash_dump(s);
        }
        break;
    }
}

void qcom_adreno_cp_reset(QcomAdrenoState *s)
{
    s->cp.running = false;
    s->cp.waiting = false;
    s->cp.protect = false;
    s->cp.level = 0;
    s->cp.marker = 0;
    s->cp.predicates = 0;
    memset(&s->cp.preamble, 0, sizeof(s->cp.preamble));
    memset(&s->cp.postamble, 0, sizeof(s->cp.postamble));
    s->cp.groups_pending = 0;
    qcom_adreno_unmap_all(s->gfx);
    qcom_adreno_3d_reset(s->gfx);
    s->cp.record = 0;
    s->cp.preempt = false;
    s->cp.leaving = false;
    s->cp.yield = false;
    timer_del(s->cp.timer);
    qemu_bh_cancel(s->cp.bh);
}

void qcom_adreno_cp_init(QcomAdrenoState *s)
{
    s->cp.payload = g_new(uint32_t, CP_MAX_PAYLOAD);
    s->gfx = qcom_adreno_3d_new(s);
    s->cp.timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cp_run, s);
    s->cp.bh = qemu_bh_new_guarded(cp_run, s,
                                   &DEVICE(s)->mem_reentrancy_guard);
}
