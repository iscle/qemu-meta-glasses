/*
 * Small RV32IMC interpreter for microcontrollers inside devices
 *
 * Machine mode only. Physical memory protection registers are storage;
 * misaligned accesses work.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/host-utils.h"
#include "exec/cpu-common.h"
#include "hw/misc/rv32_core.h"
#include "system/address-spaces.h"
#include "trace.h"

#define FETCH_PAGE              4096

#define NS_PER_INSN             10
/*
 * The other software has deadlines for what a core does, so a slice makes up
 * for delays by the main loop. This limits for how long that gets blocked.
 */
#define SLICE_MAX_NS            (2 * SCALE_MS)

void rv32_core_exception(RV32Core *c, uint32_t cause, uint32_t tval)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: exception %u at pc 0x%08x, value 0x%08x, ra 0x%08x\n",
                  c->name, cause, c->pc, tval, c->x[1]);
    c->mepc = c->pc;
    c->mcause = cause;
    c->mtval = tval;
    c->mstatus = (c->mstatus & ~(RV32_MSTATUS_MIE | RV32_MSTATUS_MPIE)) |
                 (c->mstatus & RV32_MSTATUS_MIE ? RV32_MSTATUS_MPIE : 0) |
                 RV32_MSTATUS_MPP;
    c->pc = c->ops->exception_vector ? c->ops->exception_vector(c, cause) :
            c->mtvec & (c->mtvec & 2 ? ~63u : ~3u);
}

static bool fetch16(RV32Core *c, uint32_t addr, uint32_t *insn)
{
    uint32_t base = addr & ~(FETCH_PAGE - 1);

    if (!c->fetch_valid || base != c->fetch_base) {
        if (c->fetch_valid) {
            address_space_cache_destroy(&c->fetch_cache);
            c->fetch_valid = false;
        }
        if (address_space_cache_init(&c->fetch_cache, c->as, base, FETCH_PAGE,
                                     false) < FETCH_PAGE) {
            address_space_cache_destroy(&c->fetch_cache);
            return false;
        }
        c->fetch_base = base;
        c->fetch_valid = true;
    }
    *insn = lduw_le_phys_cached(&c->fetch_cache, addr - base);
    return true;
}

static bool load(RV32Core *c, uint32_t addr, unsigned size, uint32_t *value)
{
    uint8_t buf[4] = { 0 };

    if (address_space_read(c->as, addr, MEMTXATTRS_UNSPECIFIED, buf, size) !=
        MEMTX_OK) {
        rv32_core_exception(c, RV32_EXCP_LOAD_FAULT, addr);
        return false;
    }
    *value = ldl_le_p(buf);
    return true;
}

static bool store(RV32Core *c, uint32_t addr, unsigned size, uint32_t value)
{
    uint8_t buf[4];

    stl_le_p(buf, value);
    if (address_space_write(c->as, addr, MEMTXATTRS_UNSPECIFIED, buf, size) !=
        MEMTX_OK) {
        rv32_core_exception(c, RV32_EXCP_STORE_FAULT, addr);
        return false;
    }
    return true;
}

/*
 * The cycle counter advances with virtual time rather than with instructions,
 * for delay loops to take as long as on hardware.
 */
static uint64_t cycles(RV32Core *c)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), c->freq_hz,
                    NANOSECONDS_PER_SECOND);
}

static bool csr_read(RV32Core *c, unsigned csr, uint32_t *value)
{
    if (c->ops->csr_read && c->ops->csr_read(c, csr, value)) {
        return true;
    }
    switch (csr) {
    case RV32_CSR_MSTATUS:
        *value = c->mstatus | RV32_MSTATUS_MPP;
        return true;
    case RV32_CSR_MISA:
        *value = BIT(30) | BIT('I' - 'A') | BIT('M' - 'A') | BIT('C' - 'A');
        return true;
    case RV32_CSR_MIE:
        *value = c->mie;
        return true;
    case RV32_CSR_MTVEC:
        *value = c->mtvec;
        return true;
    case RV32_CSR_MSCRATCH:
        *value = c->mscratch;
        return true;
    case RV32_CSR_MEPC:
        *value = c->mepc;
        return true;
    case RV32_CSR_MCAUSE:
        *value = c->mcause;
        return true;
    case RV32_CSR_MTVAL:
        *value = c->mtval;
        return true;
    case RV32_CSR_MCYCLE:
        *value = cycles(c);
        return true;
    case RV32_CSR_MCYCLEH:
        *value = cycles(c) >> 32;
        return true;
    case RV32_CSR_MINSTRET:
        *value = c->instret;
        return true;
    case RV32_CSR_MINSTRETH:
        *value = c->instret >> 32;
        return true;
    case RV32_CSR_MIP:
    case RV32_CSR_MHARTID:
    case 0xf11 ... 0xf13:               /* vendor, architecture, version */
    case 0x3a0 ... 0x3bf:               /* memory protection */
        *value = 0;
        return true;
    default:
        return false;
    }
}

static bool csr_write(RV32Core *c, unsigned csr, uint32_t value)
{
    if (c->ops->csr_write && c->ops->csr_write(c, csr, value)) {
        return true;
    }
    switch (csr) {
    case RV32_CSR_MSTATUS:
        c->mstatus = value & (RV32_MSTATUS_MIE | RV32_MSTATUS_MPIE);
        c->irq_check = true;
        return true;
    case RV32_CSR_MIE:
        c->mie = value;
        c->irq_check = true;
        return true;
    case RV32_CSR_MTVEC:
        c->mtvec = value;
        return true;
    case RV32_CSR_MSCRATCH:
        c->mscratch = value;
        return true;
    case RV32_CSR_MEPC:
        c->mepc = value & ~1;
        return true;
    case RV32_CSR_MCAUSE:
        c->mcause = value;
        return true;
    case RV32_CSR_MTVAL:
        c->mtval = value;
        return true;
    case RV32_CSR_MISA:
    case RV32_CSR_MCYCLE:
    case RV32_CSR_MCYCLEH:
    case RV32_CSR_MINSTRET:
    case RV32_CSR_MINSTRETH:
    case RV32_CSR_MIP:
    case 0x3a0 ... 0x3bf:
        return true;
    default:
        return false;
    }
}

static uint32_t imm_i(uint32_t i)
{
    return sextract32(i, 20, 12);
}

static uint32_t imm_s(uint32_t i)
{
    return (sextract32(i, 25, 7) << 5) | extract32(i, 7, 5);
}

static uint32_t imm_b(uint32_t i)
{
    return (sextract32(i, 31, 1) << 12) | (extract32(i, 7, 1) << 11) |
           (extract32(i, 25, 6) << 5) | (extract32(i, 8, 4) << 1);
}

static uint32_t imm_j(uint32_t i)
{
    return (sextract32(i, 31, 1) << 20) | (extract32(i, 12, 8) << 12) |
           (extract32(i, 20, 1) << 11) | (extract32(i, 21, 10) << 1);
}

static bool branch_taken(unsigned funct3, uint32_t a, uint32_t b, bool *taken)
{
    switch (funct3) {
    case 0:
        *taken = a == b;
        return true;
    case 1:
        *taken = a != b;
        return true;
    case 4:
        *taken = (int32_t)a < (int32_t)b;
        return true;
    case 5:
        *taken = (int32_t)a >= (int32_t)b;
        return true;
    case 6:
        *taken = a < b;
        return true;
    case 7:
        *taken = a >= b;
        return true;
    default:
        return false;
    }
}

static uint32_t muldiv(unsigned funct3, uint32_t a, uint32_t b)
{
    switch (funct3) {
    case 0:
        return a * b;
    case 1:
        return ((int64_t)(int32_t)a * (int32_t)b) >> 32;
    case 2:
        return ((int64_t)(int32_t)a * (uint64_t)b) >> 32;
    case 3:
        return ((uint64_t)a * b) >> 32;
    case 4:
        if (!b) {
            return -1;
        }
        return a == INT32_MIN && b == -1 ? a : (int32_t)a / (int32_t)b;
    case 5:
        return b ? a / b : -1;
    case 6:
        if (!b) {
            return a;
        }
        return a == INT32_MIN && b == -1 ? 0 : (int32_t)a % (int32_t)b;
    default:
        return b ? a % b : a;
    }
}

static bool alu(unsigned funct3, unsigned funct7, bool imm, uint32_t a,
                uint32_t b, uint32_t *r)
{
    bool alt = funct7 == 0x20;

    if (funct7 && !alt && !(imm && funct3 != 1 && funct3 != 5)) {
        return false;
    }
    switch (funct3) {
    case 0:
        *r = alt && !imm ? a - b : a + b;
        return true;
    case 1:
        *r = a << (b & 31);
        return true;
    case 2:
        *r = (int32_t)a < (int32_t)b;
        return true;
    case 3:
        *r = a < b;
        return true;
    case 4:
        *r = a ^ b;
        return true;
    case 5:
        *r = alt ? (int32_t)a >> (b & 31) : a >> (b & 31);
        return true;
    case 6:
        *r = a | b;
        return true;
    default:
        *r = a & b;
        return true;
    }
}

static void system_insn(RV32Core *c, uint32_t i, uint32_t next)
{
    unsigned funct3 = extract32(i, 12, 3);
    unsigned rd = extract32(i, 7, 5);
    unsigned rs1 = extract32(i, 15, 5);
    unsigned csr = extract32(i, 20, 12);
    uint32_t old = 0, src;

    if (funct3 == 0) {
        switch (i) {
        case 0x00000073:
            rv32_core_exception(c, RV32_EXCP_ECALL_M, 0);
            return;
        case 0x00100073:
            rv32_core_exception(c, RV32_EXCP_BREAKPOINT, c->pc);
            return;
        case 0x30200073:        /* mret */
            c->pc = c->mepc;
            c->mstatus = (c->mstatus & RV32_MSTATUS_MPIE ?
                          RV32_MSTATUS_MIE : 0) | RV32_MSTATUS_MPIE;
            if (c->ops->mret) {
                c->ops->mret(c);
            }
            c->irq_check = true;
            return;
        case 0x10500073:
            c->wfi = true;
            c->irq_check = true;
            c->pc = next;
            return;
        }
        rv32_core_exception(c, RV32_EXCP_ILLEGAL, i);
        return;
    }
    if (funct3 == 4) {
        rv32_core_exception(c, RV32_EXCP_ILLEGAL, i);
        return;
    }

    src = funct3 & 4 ? rs1 : c->x[rs1];
    if (((funct3 & 3) != 1 || rd) && !csr_read(c, csr, &old)) {
        rv32_core_exception(c, RV32_EXCP_ILLEGAL, i);
        return;
    }
    if ((funct3 & 3) == 1 || rs1) {
        switch (funct3 & 3) {
        case 2:
            src |= old;
            break;
        case 3:
            src = old & ~src;
            break;
        }
        if (!csr_write(c, csr, src)) {
            rv32_core_exception(c, RV32_EXCP_ILLEGAL, i);
            return;
        }
    }
    if (rd) {
        c->x[rd] = old;
    }
    c->pc = next;
}

static void exec32(RV32Core *c, uint32_t i, uint32_t next)
{
    unsigned rd = extract32(i, 7, 5);
    unsigned funct3 = extract32(i, 12, 3);
    unsigned funct7 = extract32(i, 25, 7);
    uint32_t a = c->x[extract32(i, 15, 5)];
    uint32_t b = c->x[extract32(i, 20, 5)];
    uint32_t r = 0;
    bool taken;

    switch (i & 0x7f) {
    case 0x37:                  /* lui */
        r = i & 0xfffff000;
        break;
    case 0x17:                  /* auipc */
        r = c->pc + (i & 0xfffff000);
        break;
    case 0x6f:                  /* jal */
        r = next;
        next = c->pc + imm_j(i);
        break;
    case 0x67:                  /* jalr */
        if (funct3) {
            goto illegal;
        }
        r = next;
        next = (a + imm_i(i)) & ~1;
        break;
    case 0x63:
        if (!branch_taken(funct3, a, b, &taken)) {
            goto illegal;
        }
        c->pc = taken ? c->pc + imm_b(i) : next;
        return;
    case 0x03:
        if (funct3 == 3 || funct3 > 5) {
            goto illegal;
        }
        if (!load(c, a + imm_i(i), 1 << (funct3 & 3), &r)) {
            return;
        }
        if (funct3 == 0) {
            r = (int8_t)r;
        } else if (funct3 == 1) {
            r = (int16_t)r;
        }
        break;
    case 0x23:
        if (funct3 > 2) {
            goto illegal;
        }
        if (store(c, a + imm_s(i), 1 << funct3, b)) {
            c->pc = next;
        }
        return;
    case 0x13:
        if (!alu(funct3, funct3 == 1 || funct3 == 5 ? funct7 : 0, true, a,
                 imm_i(i), &r)) {
            goto illegal;
        }
        break;
    case 0x33:
        if (funct7 == 1) {
            r = muldiv(funct3, a, b);
        } else if (!alu(funct3, funct7, false, a, b, &r)) {
            goto illegal;
        }
        break;
    case 0x0f:                  /* fence */
        c->pc = next;
        return;
    case 0x73:
        system_insn(c, i, next);
        return;
    default:
        goto illegal;
    }
    if (rd) {
        c->x[rd] = r;
    }
    c->pc = next;
    return;

illegal:
    rv32_core_exception(c, RV32_EXCP_ILLEGAL, i);
}

#define OP_I(op, f3, rd, rs1, imm) \
    (((uint32_t)(imm) << 20) | ((rs1) << 15) | ((f3) << 12) | ((rd) << 7) | (op))
#define OP_R(f7, f3, rd, rs1, rs2) \
    (((uint32_t)(f7) << 25) | ((rs2) << 20) | ((rs1) << 15) | ((f3) << 12) | \
     ((rd) << 7) | 0x33)
#define OP_S(f3, rs1, rs2, imm) \
    ((extract32(imm, 5, 7) << 25) | ((rs2) << 20) | ((rs1) << 15) | \
     ((f3) << 12) | (extract32(imm, 0, 5) << 7) | 0x23)

static uint32_t op_jal(unsigned rd, uint32_t imm)
{
    return (extract32(imm, 20, 1) << 31) | (extract32(imm, 1, 10) << 21) |
           (extract32(imm, 11, 1) << 20) | (extract32(imm, 12, 8) << 12) |
           (rd << 7) | 0x6f;
}

static uint32_t op_branch(unsigned f3, unsigned rs1, uint32_t imm)
{
    return (extract32(imm, 12, 1) << 31) | (extract32(imm, 5, 6) << 25) |
           (rs1 << 15) | (f3 << 12) | (extract32(imm, 1, 4) << 8) |
           (extract32(imm, 11, 1) << 7) | 0x63;
}

/* Expand a compressed instruction; 0 if it is not valid */
static uint32_t expand(uint32_t i)
{
    unsigned rd = extract32(i, 7, 5);
    unsigned rs2 = extract32(i, 2, 5);
    unsigned rdp = 8 + extract32(i, 7, 3);
    unsigned rs2p = 8 + extract32(i, 2, 3);
    uint32_t imm6 = (sextract32(i, 12, 1) << 5) | extract32(i, 2, 5);
    uint32_t imm;

    switch (((i & 3) << 3) | extract32(i, 13, 3)) {
    case 0x00:                  /* c.addi4spn */
        imm = (extract32(i, 11, 2) << 4) | (extract32(i, 7, 4) << 6) |
              (extract32(i, 6, 1) << 2) | (extract32(i, 5, 1) << 3);
        return imm ? OP_I(0x13, 0, rs2p, 2, imm) : 0;
    case 0x02:                  /* c.lw */
    case 0x06:                  /* c.sw */
        imm = (extract32(i, 10, 3) << 3) | (extract32(i, 6, 1) << 2) |
              (extract32(i, 5, 1) << 6);
        return i & 0x8000 ? OP_S(2, rdp, rs2p, imm) :
                            OP_I(0x03, 2, rs2p, rdp, imm);
    case 0x08:                  /* c.addi */
        return OP_I(0x13, 0, rd, rd, imm6);
    case 0x09:                  /* c.jal */
    case 0x0d:                  /* c.j */
        imm = (sextract32(i, 12, 1) << 11) | (extract32(i, 11, 1) << 4) |
              (extract32(i, 9, 2) << 8) | (extract32(i, 8, 1) << 10) |
              (extract32(i, 7, 1) << 6) | (extract32(i, 6, 1) << 7) |
              (extract32(i, 3, 3) << 1) | (extract32(i, 2, 1) << 5);
        return op_jal(i & 0x8000 ? 0 : 1, imm);
    case 0x0a:                  /* c.li */
        return OP_I(0x13, 0, rd, 0, imm6);
    case 0x0b:
        if (rd == 2) {          /* c.addi16sp */
            imm = (sextract32(i, 12, 1) << 9) | (extract32(i, 6, 1) << 4) |
                  (extract32(i, 5, 1) << 6) | (extract32(i, 3, 2) << 7) |
                  (extract32(i, 2, 1) << 5);
            return imm ? OP_I(0x13, 0, 2, 2, imm) : 0;
        }
        return imm6 ? (imm6 << 12) | (rd << 7) | 0x37 : 0;
    case 0x0c:
        switch (extract32(i, 10, 2)) {
        case 0:                 /* c.srli */
        case 1:                 /* c.srai */
            return i & 0x1000 ? 0 :
                   OP_I(0x13, 5, rdp, rdp,
                        extract32(i, 2, 5) | (i & 0x400 ? 0x400 : 0));
        case 2:                 /* c.andi */
            return OP_I(0x13, 7, rdp, rdp, imm6);
        }
        if (i & 0x1000) {
            return 0;
        }
        switch (extract32(i, 5, 2)) {
        case 0:
            return OP_R(0x20, 0, rdp, rdp, rs2p);
        case 1:
            return OP_R(0, 4, rdp, rdp, rs2p);
        case 2:
            return OP_R(0, 6, rdp, rdp, rs2p);
        default:
            return OP_R(0, 7, rdp, rdp, rs2p);
        }
    case 0x0e:                  /* c.beqz */
    case 0x0f:                  /* c.bnez */
        imm = (sextract32(i, 12, 1) << 8) | (extract32(i, 10, 2) << 3) |
              (extract32(i, 5, 2) << 6) | (extract32(i, 3, 2) << 1) |
              (extract32(i, 2, 1) << 5);
        return op_branch(extract32(i, 13, 1), rdp, imm);
    case 0x10:                  /* c.slli */
        return i & 0x1000 ? 0 : OP_I(0x13, 1, rd, rd, rs2);
    case 0x12:                  /* c.lwsp */
        imm = (extract32(i, 12, 1) << 5) | (extract32(i, 4, 3) << 2) |
              (extract32(i, 2, 2) << 6);
        return rd ? OP_I(0x03, 2, rd, 2, imm) : 0;
    case 0x14:
        if (!(i & 0x1000)) {
            if (rs2) {          /* c.mv */
                return OP_R(0, 0, rd, 0, rs2);
            }
            return rd ? OP_I(0x67, 0, 0, rd, 0) : 0;
        }
        if (rs2) {              /* c.add */
            return OP_R(0, 0, rd, rd, rs2);
        }
        return rd ? OP_I(0x67, 0, 1, rd, 0) : 0x00100073;
    case 0x16:                  /* c.swsp */
        imm = (extract32(i, 9, 4) << 2) | (extract32(i, 7, 2) << 6);
        return OP_S(2, 2, rs2, imm);
    default:
        return 0;
    }
}

static void run_insns(RV32Core *c, unsigned max)
{
    for (unsigned n = 0; n < max; n++) {
        uint32_t insn, high, next;

        if (c->irq_check) {
            c->irq_check = false;
            c->ops->check_irq(c);
        }
        if (c->wfi) {
            return;
        }

        if (!fetch16(c, c->pc, &insn)) {
            rv32_core_exception(c, RV32_EXCP_INSN_FAULT, c->pc);
            return;
        }
        next = c->pc + 2;
        if ((insn & 3) != 3) {
            uint32_t full = expand(insn);

            if (!full) {
                rv32_core_exception(c, RV32_EXCP_ILLEGAL, insn);
                continue;
            }
            insn = full;
        } else {
            if (!fetch16(c, next, &high)) {
                rv32_core_exception(c, RV32_EXCP_INSN_FAULT, next);
                return;
            }
            insn |= high << 16;
            next += 2;
        }
        exec32(c, insn, next);
        c->instret++;
    }
}

void rv32_core_kick(RV32Core *c, QEMUTimer *timer)
{
    if (!timer_pending(timer)) {
        c->last_run = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        timer_mod(timer, c->last_run);
    }
}

void rv32_core_run(RV32Core *c)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t elapsed = now - c->last_run;

    c->last_run = now;
    run_insns(c, CLAMP(elapsed, RV32_SLICE_NS, SLICE_MAX_NS) / NS_PER_INSN);
}

void rv32_core_reset(RV32Core *c, uint32_t pc)
{
    memset(c->x, 0, sizeof(c->x));
    c->pc = pc;
    c->mstatus = 0;
    c->mie = 0;
    c->mtvec = 0;
    c->mscratch = 0;
    c->mepc = 0;
    c->mcause = 0;
    c->mtval = 0;
    c->instret = 0;
    c->wfi = false;
    c->irq_check = true;
    if (c->fetch_valid) {
        address_space_cache_destroy(&c->fetch_cache);
        c->fetch_valid = false;
    }
}

const VMStateDescription vmstate_rv32_core = {
    .name = "rv32-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(x, RV32Core, 32),
        VMSTATE_UINT32(pc, RV32Core),
        VMSTATE_UINT32(mstatus, RV32Core),
        VMSTATE_UINT32(mie, RV32Core),
        VMSTATE_UINT32(mtvec, RV32Core),
        VMSTATE_UINT32(mscratch, RV32Core),
        VMSTATE_UINT32(mepc, RV32Core),
        VMSTATE_UINT32(mcause, RV32Core),
        VMSTATE_UINT32(mtval, RV32Core),
        VMSTATE_UINT64(instret, RV32Core),
        VMSTATE_BOOL(wfi, RV32Core),
        VMSTATE_BOOL(irq_check, RV32Core),
        VMSTATE_END_OF_LIST()
    },
};
