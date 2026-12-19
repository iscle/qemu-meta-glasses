/*
 * Arm MMU-500 (SMMUv2) as integrated in Qualcomm SoCs
 *
 * See the Arm System Memory Management Unit Architecture Specification,
 * SMMU architecture version 2.0 (IHI 0062), and the CoreLink MMU-500
 * Technical Reference Manual (DDI 0517).
 *
 * The page table walker and the TLB are the ones of the SMMUv3 model, and
 * there are these limits:
 *  - only the AArch64 formats of the translation tables work;
 *  - a fault always terminates the transaction. There are no stalls;
 *  - address translation operations, the performance monitors and the memory
 *    attributes are not implemented.
 *
 * Of the implementation defined registers, only a handshake that TrustZone
 * uses to hold the translation buffer units does anything.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "hw/arm/qcom_smmu500.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/registerfields.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define PAGE_SHIFT              12
#define PAGE_SIZE               (1 << PAGE_SHIFT)

/*
 * Global register space 0. The registers below 0x200 are banked by security
 * state. Secure software finds the non-secure ones at NS_BANK.
 */
#define NS_BANK                 0x400

REG32(CR0, 0x0)
    FIELD(CR0, CLIENTPD, 0, 1)
    FIELD(CR0, GFIE, 2, 1)
    FIELD(CR0, USFCFG, 10, 1)
REG32(SCR1, 0x4)
    FIELD(SCR1, NSNUMCBO, 0, 8)
    FIELD(SCR1, NSNUMSMRGO, 8, 8)
    FIELD(SCR1, NSNUMIRPTO, 16, 8)
REG32(ACR, 0x10)
REG32(IDR0, 0x20)
    FIELD(IDR0, NUMSMRG, 0, 8)
    FIELD(IDR0, NUMSIDB, 9, 4)
    FIELD(IDR0, BTM, 13, 1)
    FIELD(IDR0, NUMIRPT, 16, 8)
    FIELD(IDR0, ATOSNS, 26, 1)
    FIELD(IDR0, SMS, 27, 1)
    FIELD(IDR0, NTS, 28, 1)
    FIELD(IDR0, S2TS, 29, 1)
    FIELD(IDR0, S1TS, 30, 1)
    FIELD(IDR0, SES, 31, 1)
REG32(IDR1, 0x24)
    FIELD(IDR1, NUMCB, 0, 8)
    FIELD(IDR1, NUMSSDNDXB, 8, 4)
    FIELD(IDR1, SSDTP, 12, 2)
    FIELD(IDR1, NUMPAGENDXB, 28, 3)
REG32(IDR2, 0x28)
    FIELD(IDR2, IAS, 0, 4)
    FIELD(IDR2, OAS, 4, 4)
    FIELD(IDR2, UBS, 8, 4)
    FIELD(IDR2, PTFSV8_4KB, 12, 1)
    FIELD(IDR2, PTFSV8_16KB, 13, 1)
    FIELD(IDR2, PTFSV8_64KB, 14, 1)
REG32(IDR7, 0x3c)
    FIELD(IDR7, MINOR, 0, 4)
    FIELD(IDR7, MAJOR, 4, 4)
REG32(GFAR, 0x40)
REG32(GFSR, 0x48)
    FIELD(GFSR, USF, 1, 1)
    FIELD(GFSR, MULTI, 31, 1)
REG32(GFSRRESTORE, 0x4c)
REG32(GFSYNR0, 0x50)
    FIELD(GFSYNR0, WNR, 1, 1)
REG32(GFSYNR1, 0x54)
REG32(STLBIALL, 0x60)
REG32(TLBIVMID, 0x64)
REG32(TLBIALLNSNH, 0x68)
REG32(TLBIALLH, 0x6c)
REG32(TLBGSYNC, 0x70)
REG32(TLBGSTATUS, 0x74)
#define GR0_BANKED_END          0x200
#define GR0_SMR                 0x800
#define   SMR_VALID             BIT(31)
#define GR0_S2CR                0xc00
REG32(S2CR, 0xc00)
    FIELD(S2CR, CBNDX, 0, 8)
    FIELD(S2CR, TYPE, 16, 2)
#define   S2CR_TYPE_TRANSLATE   0
#define   S2CR_TYPE_BYPASS      1

/* Global register space 1 */
#define GR1_CBAR                0x1000
REG32(CBAR, 0x1000)
    FIELD(CBAR, VMID, 0, 8)
    FIELD(CBAR, S2_CBNDX, 8, 8)
    FIELD(CBAR, TYPE, 16, 2)
    FIELD(CBAR, IRPTNDX, 24, 8)
#define   CBAR_TYPE_S2          0
#define   CBAR_TYPE_S1          1
#define   CBAR_TYPE_S1_S2_FAULT 2
#define   CBAR_TYPE_S1_S2       3
#define GR1_CBFRSYNRA           0x1400
#define GR1_CBA2R               0x1800
#define   CBA2R_VA64            BIT(0)

/* Security state of the stream IDs: one bit each, set if non-secure */
#define SSDR                    0x4000
#define SSDR_END                0x5000

/*
 * Implementation defined: one bit per translation buffer unit. TrustZone
 * changes settings while this holds all of them.
 */
#define IMPL_TBU_HOLD           0x75f8
#define IMPL_TBU_HOLD_ACK       0x75fc

/* Context banks */
REG32(SCTLR, 0x0)
    FIELD(SCTLR, M, 0, 1)
    FIELD(SCTLR, AFFD, 3, 1)
    FIELD(SCTLR, CFIE, 6, 1)
#define CB_TCR2                 0x010
#define CB_TTBR0                0x020
#define CB_TTBR1                0x028
#define CB_TCR                  0x030
REG32(TCR, 0x30)
    FIELD(TCR, T0SZ, 0, 6)
    FIELD(TCR, SL0, 6, 2)
    FIELD(TCR, EPD0, 7, 1)
    FIELD(TCR, TG0, 14, 2)
    FIELD(TCR, T1SZ, 16, 6)
    FIELD(TCR, PS, 16, 3)
    FIELD(TCR, A1, 22, 1)
    FIELD(TCR, EPD1, 23, 1)
    FIELD(TCR, TG1, 30, 2)
REG32(TCR2, 0x10)
    FIELD(TCR2, PASIZE, 0, 3)
    FIELD(TCR2, TBI0, 5, 1)
    FIELD(TCR2, TBI1, 6, 1)
#define CB_FSR                  0x058
REG32(FSR, 0x58)
    FIELD(FSR, TF, 1, 1)
    FIELD(FSR, AFF, 2, 1)
    FIELD(FSR, PF, 3, 1)
    FIELD(FSR, EF, 4, 1)
    FIELD(FSR, ASF, 7, 1)
    FIELD(FSR, FORMAT, 9, 2)
    FIELD(FSR, MULTI, 31, 1)
#define   FSR_FORMAT_AA64       2
#define   FSR_FAULTS            (R_FSR_TF_MASK | R_FSR_AFF_MASK | \
                                 R_FSR_PF_MASK | R_FSR_EF_MASK | \
                                 R_FSR_ASF_MASK | R_FSR_MULTI_MASK)
#define CB_FSRRESTORE           0x05c
#define CB_FAR                  0x060
#define CB_FSYNR0               0x068
REG32(FSYNR0, 0x68)
    FIELD(FSYNR0, WNR, 4, 1)
    FIELD(FSYNR0, S1CBNDX, 16, 8)
#define CB_IPAFAR               0x070
#define CB_TLBIVA               0x600
#define CB_TLBIVAA              0x608
#define CB_TLBIASID             0x610
#define CB_TLBIALL              0x618
#define CB_TLBIVAL              0x620
#define CB_TLBIVAAL             0x628
#define CB_TLBIIPAS2            0x630
#define CB_TLBIIPAS2L           0x638
#define CB_TLBSTATUS            0x7f4

/* Addresses have 36 bits: IAS and OAS of IDR2 */
#define ADDRESS_SIZE            1
/* Upstream addresses have up to 49 bits; the top one selects the table */
#define UPSTREAM_BITS           49
#define UPSTREAM_SIZE           5

/* The TLB is shared by both security states: this marks the secure VMIDs */
#define VMID_SECURE             BIT(16)

typedef struct QcomSmmu500Master {
    IOMMUMemoryRegion iommu;
    QcomSmmu500State *smmu;
    uint16_t sid;
} QcomSmmu500Master;

static uint32_t smmu_reg(QcomSmmu500State *s, hwaddr offset)
{
    return s->regs[offset / 4];
}

static uint64_t smmu_reg64(QcomSmmu500State *s, hwaddr offset)
{
    return deposit64(smmu_reg(s, offset), 32, 32, smmu_reg(s, offset + 4));
}

static hwaddr smmu_cb(QcomSmmu500State *s, unsigned cb)
{
    return (1ULL << (s->page_bits + PAGE_SHIFT)) + cb * PAGE_SIZE;
}

/* The resources from these on belong to the secure side */
static unsigned smmu_ns_contexts(QcomSmmu500State *s)
{
    return FIELD_EX32(s->regs[R_SCR1], SCR1, NSNUMCBO);
}

static unsigned smmu_ns_groups(QcomSmmu500State *s)
{
    return FIELD_EX32(s->regs[R_SCR1], SCR1, NSNUMSMRGO);
}

static void smmu_update_irqs(QcomSmmu500State *s)
{
    DECLARE_BITMAP(level, QCOM_SMMU500_MAX_CBS) = { };
    uint32_t cr0 = smmu_reg(s, NS_BANK + A_CR0);

    for (int i = 0; i < s->contexts; i++) {
        hwaddr cb = smmu_cb(s, i);
        unsigned n = FIELD_EX32(smmu_reg(s, GR1_CBAR + i * 4), CBAR, IRPTNDX);

        if ((smmu_reg(s, cb + CB_FSR) & FSR_FAULTS) &&
            FIELD_EX32(smmu_reg(s, cb), SCTLR, CFIE) && n < s->contexts) {
            set_bit(n, level);
        }
    }
    for (int i = 0; i < s->contexts; i++) {
        qemu_set_irq(s->cb_irq[i], test_bit(i, level));
    }
    qemu_set_irq(s->irq, smmu_reg(s, NS_BANK + A_GFSR) &&
                         FIELD_EX32(cr0, CR0, GFIE));
}

/* Translation */

static void smmu_global_fault(QcomSmmu500State *s, bool secure, uint16_t sid,
                              hwaddr addr, bool write)
{
    uint32_t *bank = s->regs + (secure ? 0 : NS_BANK / 4);

    qemu_log_mask(LOG_GUEST_ERROR, "%s: no mapping for %s stream 0x%x, "
                  "address 0x%" HWADDR_PRIx "\n", object_get_canonical_path(
                  OBJECT(s)), secure ? "secure" : "non-secure", sid, addr);
    if (bank[R_GFSR]) {
        bank[R_GFSR] |= R_GFSR_MULTI_MASK;
    } else {
        bank[R_GFSR] = R_GFSR_USF_MASK;
        bank[R_GFAR] = addr;
        bank[R_GFAR + 1] = addr >> 32;
        bank[R_GFSYNR0] = write ? R_GFSYNR0_WNR_MASK : 0;
        bank[R_GFSYNR1] = sid;
    }
    smmu_update_irqs(s);
}

static void smmu_context_fault(QcomSmmu500State *s, unsigned cb,
                               unsigned s1_cb, uint16_t sid, hwaddr addr,
                               bool write, const SMMUPTWEventInfo *info)
{
    uint32_t *regs = s->regs + smmu_cb(s, cb) / 4;
    uint32_t fsr;

    switch (info->type) {
    case SMMU_PTW_ERR_WALK_EABT:
        fsr = R_FSR_EF_MASK;
        break;
    case SMMU_PTW_ERR_ADDR_SIZE:
        fsr = R_FSR_ASF_MASK;
        break;
    case SMMU_PTW_ERR_ACCESS:
        fsr = R_FSR_AFF_MASK;
        break;
    case SMMU_PTW_ERR_PERMISSION:
        fsr = R_FSR_PF_MASK;
        break;
    default:
        fsr = R_FSR_TF_MASK;
        break;
    }
    trace_qcom_smmu500_fault(cb, sid, addr, write, fsr);
    if (regs[R_FSR] & FSR_FAULTS) {
        regs[R_FSR] |= R_FSR_MULTI_MASK;
    } else {
        regs[R_FSR] = FIELD_DP32(fsr, FSR, FORMAT, FSR_FORMAT_AA64);
        regs[CB_FAR / 4] = addr;
        regs[CB_FAR / 4 + 1] = addr >> 32;
        regs[R_FSYNR0] = FIELD_DP32(FIELD_DP32(0, FSYNR0, WNR, write),
                                    FSYNR0, S1CBNDX, s1_cb);
        if (info->stage == SMMU_STAGE_2) {
            regs[CB_IPAFAR / 4] = info->addr;
            regs[CB_IPAFAR / 4 + 1] = info->addr >> 32;
        }
        s->regs[(GR1_CBFRSYNRA + cb * 4) / 4] = sid;
    }
    smmu_update_irqs(s);
}

static uint8_t smmu_pa_bits(unsigned size)
{
    static const uint8_t bits[] = { 32, 36, 40, 42, 44, 48, 48, 48 };

    return bits[MIN(size, ADDRESS_SIZE)];
}

static uint8_t smmu_tg0(unsigned tg)
{
    static const uint8_t shift[] = { 12, 16, 14, 12 };

    return shift[tg];
}

static uint8_t smmu_tg1(unsigned tg)
{
    static const uint8_t shift[] = { 12, 14, 12, 16 };

    return shift[tg];
}

static int smmu_context_vmid(QcomSmmu500State *s, unsigned cb)
{
    return FIELD_EX32(smmu_reg(s, GR1_CBAR + cb * 4), CBAR, VMID) |
           (cb >= smmu_ns_contexts(s) ? VMID_SECURE : 0);
}

static void smmu_stage1_config(QcomSmmu500State *s, unsigned n,
                               SMMUTransCfg *cfg)
{
    hwaddr cb = smmu_cb(s, n);
    uint32_t tcr = smmu_reg(s, cb + CB_TCR);
    uint32_t tcr2 = smmu_reg(s, cb + CB_TCR2);
    uint64_t ttbr[2] = {
        smmu_reg64(s, cb + CB_TTBR0), smmu_reg64(s, cb + CB_TTBR1)
    };

    cfg->aa64 = true;
    cfg->affd = FIELD_EX32(smmu_reg(s, cb), SCTLR, AFFD);
    cfg->oas = smmu_pa_bits(FIELD_EX32(tcr2, TCR2, PASIZE));
    cfg->tbi = FIELD_EX32(tcr2, TCR2, TBI0) |
               FIELD_EX32(tcr2, TCR2, TBI1) << 1;
    cfg->asid = extract64(ttbr[FIELD_EX32(tcr, TCR, A1)], 48, 16);
    cfg->tt[0].disabled = FIELD_EX32(tcr, TCR, EPD0);
    cfg->tt[0].tsz = FIELD_EX32(tcr, TCR, T0SZ);
    cfg->tt[0].granule_sz = smmu_tg0(FIELD_EX32(tcr, TCR, TG0));
    cfg->tt[1].disabled = FIELD_EX32(tcr, TCR, EPD1);
    cfg->tt[1].tsz = FIELD_EX32(tcr, TCR, T1SZ);
    cfg->tt[1].granule_sz = smmu_tg1(FIELD_EX32(tcr, TCR, TG1));
    for (int i = 0; i < 2; i++) {
        cfg->tt[i].ttb = extract64(ttbr[i], 0, 48);
    }
}

static void smmu_stage2_config(QcomSmmu500State *s, unsigned n,
                               SMMUTransCfg *cfg)
{
    hwaddr cb = smmu_cb(s, n);
    uint32_t tcr = smmu_reg(s, cb + CB_TCR);

    cfg->oas = smmu_pa_bits(ADDRESS_SIZE);
    cfg->s2cfg.tsz = FIELD_EX32(tcr, TCR, T0SZ);
    cfg->s2cfg.sl0 = FIELD_EX32(tcr, TCR, SL0);
    cfg->s2cfg.granule_sz = smmu_tg0(FIELD_EX32(tcr, TCR, TG0));
    cfg->s2cfg.eff_ps = smmu_pa_bits(FIELD_EX32(tcr, TCR, PS));
    cfg->s2cfg.affd = FIELD_EX32(smmu_reg(s, cb), SCTLR, AFFD);
    cfg->s2cfg.vttb = extract64(smmu_reg64(s, cb + CB_TTBR0), 0, 48);
}

static bool smmu_context_on(QcomSmmu500State *s, unsigned cb)
{
    return FIELD_EX32(smmu_reg(s, smmu_cb(s, cb)), SCTLR, M);
}

/* Translate @addr in context @cb into @entry. Returns false on a fault. */
static bool smmu_context_translate(QcomSmmu500State *s, unsigned cb,
                                   uint16_t sid, hwaddr addr, bool write,
                                   IOMMUTLBEntry *entry)
{
    uint32_t cbar = smmu_reg(s, GR1_CBAR + cb * 4);
    unsigned type = FIELD_EX32(cbar, CBAR, TYPE);
    unsigned s2_cb = cb;
    bool stage1 = false, stage2 = false;
    SMMUPTWEventInfo info = { };
    SMMUTransCfg cfg = { .asid = -1 };
    SMMUTLBEntry *tlbe;

    if (type == CBAR_TYPE_S2) {
        stage2 = smmu_context_on(s, cb);
    } else {
        stage1 = smmu_context_on(s, cb);
        if (type == CBAR_TYPE_S1_S2_FAULT) {
            info.stage = SMMU_STAGE_2;
            info.type = SMMU_PTW_ERR_TRANSLATION;
            smmu_context_fault(s, cb, cb, sid, addr, write, &info);
            return false;
        }
        if (type == CBAR_TYPE_S1_S2) {
            s2_cb = FIELD_EX32(cbar, CBAR, S2_CBNDX);
            stage2 = s2_cb < s->contexts && smmu_context_on(s, s2_cb);
        }
    }
    if (!stage1 && !stage2) {
        return true;
    }
    if (!(smmu_reg(s, GR1_CBA2R + cb * 4) & CBA2R_VA64)) {
        qemu_log_mask(LOG_UNIMP, "qcom-smmu500: context %u uses AArch32 "
                      "translation tables\n", cb);
        return false;
    }

    cfg.s2cfg.vmid = smmu_context_vmid(s, cb);
    if (stage1) {
        smmu_stage1_config(s, cb, &cfg);
        if (!cfg.tt[1].disabled) {
            addr = sextract64(addr, 0, UPSTREAM_BITS);
        }
        cfg.stage = SMMU_STAGE_1;
    }
    if (stage2) {
        smmu_stage2_config(s, s2_cb, &cfg);
        cfg.stage = stage1 ? SMMU_NESTED : SMMU_STAGE_2;
    }
    tlbe = smmu_translate(ARM_SMMU(s), &cfg, addr,
                          write ? IOMMU_WO : IOMMU_RO, &info);
    if (!tlbe) {
        smmu_context_fault(s, info.stage == SMMU_STAGE_2 ? s2_cb : cb, cb,
                           sid, addr, write, &info);
        return false;
    }
    entry->translated_addr = CACHED_ENTRY_TO_ADDR(tlbe, addr) &
                             ~entry->addr_mask;
    entry->perm = tlbe->entry.perm & tlbe->parent_perm;
    return true;
}

/* Required for processors. The attributes make no difference here. */
static int smmu_master_attrs_to_index(IOMMUMemoryRegion *mr, MemTxAttrs attrs)
{
    return 0;
}

static IOMMUTLBEntry smmu_master_translate(IOMMUMemoryRegion *mr, hwaddr addr,
                                           IOMMUAccessFlags flag,
                                           int iommu_idx)
{
    /* A processor behind the SMMU gets here on a TLB miss without the lock */
    BQL_LOCK_GUARD();
    QcomSmmu500Master *m = container_of(mr, QcomSmmu500Master, iommu);
    QcomSmmu500State *s = m->smmu;
    bool write = flag & IOMMU_WO;
    bool secure = !extract32(smmu_reg(s, SSDR + m->sid / 32 * 4),
                             m->sid % 32, 1);
    uint32_t cr0 = smmu_reg(s, (secure ? 0 : NS_BANK) + A_CR0);
    unsigned first = secure ? smmu_ns_groups(s) : 0;
    unsigned end = secure ? s->stream_groups : smmu_ns_groups(s);
    IOMMUTLBEntry entry = {
        .target_as = &ARM_SMMU(s)->memory_as,
        .iova = addr & ~(hwaddr)(PAGE_SIZE - 1),
        .translated_addr = addr & ~(hwaddr)(PAGE_SIZE - 1),
        .addr_mask = PAGE_SIZE - 1,
        .perm = IOMMU_RW,
    };

    if (FIELD_EX32(cr0, CR0, CLIENTPD)) {
        return entry;
    }
    for (unsigned i = first; i < end; i++) {
        uint32_t smr = smmu_reg(s, GR0_SMR + i * 4);
        uint32_t s2cr = smmu_reg(s, GR0_S2CR + i * 4);
        unsigned cb = FIELD_EX32(s2cr, S2CR, CBNDX);

        if (!(smr & SMR_VALID) ||
            ((smr ^ m->sid) & ~(smr >> 16) & 0x7fff)) {
            continue;
        }
        switch (FIELD_EX32(s2cr, S2CR, TYPE)) {
        case S2CR_TYPE_TRANSLATE:
            if (cb >= s->contexts ||
                !smmu_context_translate(s, cb, m->sid, addr, write, &entry)) {
                entry.perm = IOMMU_NONE;
            }
            break;
        case S2CR_TYPE_BYPASS:
            break;
        default:
            entry.perm = IOMMU_NONE;
            break;
        }
        trace_qcom_smmu500_translate(m->sid, secure, i, addr,
                                     entry.translated_addr, entry.perm);
        return entry;
    }
    if (FIELD_EX32(cr0, CR0, USFCFG)) {
        smmu_global_fault(s, secure, m->sid, addr, write);
        entry.perm = IOMMU_NONE;
    }
    return entry;
}

MemoryRegion *qcom_smmu500_master(QcomSmmu500State *s, const char *name,
                                  uint16_t sid)
{
    QcomSmmu500Master *m = g_new0(QcomSmmu500Master, 1);

    m->smmu = s;
    m->sid = sid;
    memory_region_init_iommu(&m->iommu, sizeof(m->iommu),
                             TYPE_QCOM_SMMU500_MEMORY_REGION, OBJECT(s), name,
                             1ULL << UPSTREAM_BITS);
    g_ptr_array_add(s->masters, &m->iommu);
    return MEMORY_REGION(&m->iommu);
}

/* Processors behind the SMMU have TLBs of their own */
static void smmu_notify_masters(QcomSmmu500State *s)
{
    for (unsigned i = 0; i < s->masters->len; i++) {
        IOMMUMemoryRegion *mr = g_ptr_array_index(s->masters, i);
        IOMMUTLBEvent event = {
            .type = IOMMU_NOTIFIER_UNMAP,
            .entry = {
                .target_as = &ARM_SMMU(s)->memory_as,
                .addr_mask = HWADDR_MAX,
                .perm = IOMMU_NONE,
            },
        };

        memory_region_notify_iommu(mr, 0, event);
    }
}

/* Registers */

/*
 * Returns the place of a register that the security state of the access may
 * use, or -1.
 */
static int64_t smmu_locate(QcomSmmu500State *s, hwaddr offset, bool secure)
{
    if (offset >= smmu_cb(s, 0)) {
        unsigned cb = (offset - smmu_cb(s, 0)) >> PAGE_SHIFT;

        return cb < (secure ? s->contexts : smmu_ns_contexts(s)) ? offset : -1;
    }
    if (offset >= GR0_SMR && offset < PAGE_SIZE) {
        unsigned group = (offset & 0x3ff) / 4;

        return group < (secure ? s->stream_groups : smmu_ns_groups(s)) ?
               offset : -1;
    }
    if (offset >= GR1_CBAR && offset < GR1_CBAR + PAGE_SIZE) {
        unsigned cb = (offset & 0x3ff) / 4;

        return cb < (secure ? s->contexts : smmu_ns_contexts(s)) ? offset : -1;
    }
    if (secure) {
        return offset;
    }
    if (offset >= SSDR && offset < SSDR_END) {
        return -1;
    }
    if (offset < PAGE_SIZE) {
        if (offset >= GR0_BANKED_END || offset == A_SCR1 ||
            offset == A_STLBIALL) {
            return -1;
        }
        if (!(offset >= A_IDR0 && offset <= A_IDR7) &&
            !(offset >= A_TLBIVMID && offset <= A_TLBIALLH)) {
            return offset + NS_BANK;
        }
    }
    return offset;
}

static MemTxResult smmu_read(void *opaque, hwaddr offset, uint64_t *data,
                             unsigned size, MemTxAttrs attrs)
{
    QcomSmmu500State *s = opaque;
    int64_t reg = smmu_locate(s, offset, attrs.secure);
    uint32_t scr1 = s->regs[R_SCR1];

    if (reg < 0) {
        *data = 0;
        return MEMTX_OK;
    }
    *data = s->regs[reg / 4];
    if (!attrs.secure) {
        /* The resources of the secure side are not visible */
        if (reg == A_IDR0) {
            *data = FIELD_DP32(*data, IDR0, NUMSMRG, smmu_ns_groups(s));
            *data = FIELD_DP32(*data, IDR0, NUMIRPT,
                               FIELD_EX32(scr1, SCR1, NSNUMIRPTO));
            *data = FIELD_DP32(*data, IDR0, SES, 0);
        } else if (reg == A_IDR1) {
            *data = FIELD_DP32(*data, IDR1, NUMCB, smmu_ns_contexts(s));
        }
    }
    if (reg == IMPL_TBU_HOLD_ACK) {
        *data = s->regs[IMPL_TBU_HOLD / 4];
    }
    if (size == 8) {
        *data = deposit64(*data, 32, 32, s->regs[reg / 4 + 1]);
    }
    trace_qcom_smmu500_read(offset, *data, size, attrs.secure);
    return MEMTX_OK;
}

static void smmu_context_tlbi(QcomSmmu500State *s, unsigned cb, unsigned op,
                              uint64_t value)
{
    SMMUState *bs = ARM_SMMU(s);
    int vmid = smmu_context_vmid(s, cb);
    bool va64 = smmu_reg(s, GR1_CBA2R + cb * 4) & CBA2R_VA64;
    uint8_t shift = smmu_tg0(FIELD_EX32(smmu_reg(s, smmu_cb(s, cb) + CB_TCR),
                                        TCR, TG0));
    int asid = va64 ? extract64(value, 48, 16) : extract64(value, 0, 8);
    hwaddr va = va64 ? sextract64(value, 0, 44) << 12 : value & ~0xfffULL;

    va &= ~(hwaddr)MAKE_64BIT_MASK(0, shift);
    switch (op) {
    case CB_TLBIVA:
    case CB_TLBIVAL:
        smmu_iotlb_inv_iova(bs, asid, vmid, va, (shift - 10) / 2, 1, 0);
        break;
    case CB_TLBIVAA:
    case CB_TLBIVAAL:
        smmu_iotlb_inv_iova(bs, -1, vmid, va, (shift - 10) / 2, 1, 0);
        break;
    case CB_TLBIASID:
        smmu_iotlb_inv_asid_vmid(bs, extract32(value, 0, 16), vmid);
        break;
    case CB_TLBIIPAS2:
    case CB_TLBIIPAS2L:
        /* Entries of nested translations have no intermediate address */
    case CB_TLBIALL:
        smmu_iotlb_inv_vmid(bs, vmid);
        break;
    }
}

static void smmu_context_write(QcomSmmu500State *s, unsigned cb,
                               unsigned offset, uint64_t value, unsigned size)
{
    uint32_t *regs = s->regs + smmu_cb(s, cb) / 4;

    switch (offset) {
    case CB_FSR:
        regs[offset / 4] &= ~value;
        smmu_update_irqs(s);
        return;
    case CB_FSRRESTORE:
        regs[CB_FSR / 4] = value;
        smmu_update_irqs(s);
        return;
    case CB_TLBSTATUS:
        return;
    case CB_TLBIVA ... CB_TLBIIPAS2L:
        if (size == 4) {
            /* The upper halves are written first */
            if (offset % 8) {
                regs[offset / 4] = value;
                return;
            }
            value = deposit64(value, 32, 32, regs[offset / 4 + 1]);
        }
        regs[offset / 4 + 1] = 0;
        smmu_context_tlbi(s, cb, offset, value);
        smmu_notify_masters(s);
        return;
    }
    regs[offset / 4] = value;
    if (size == 8) {
        regs[offset / 4 + 1] = value >> 32;
    }
    if (offset == A_SCTLR) {
        smmu_update_irqs(s);
    }
}

static MemTxResult smmu_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size, MemTxAttrs attrs)
{
    QcomSmmu500State *s = opaque;
    SMMUState *bs = ARM_SMMU(s);
    int64_t reg = smmu_locate(s, offset, attrs.secure);

    trace_qcom_smmu500_write(offset, value, size, attrs.secure);
    if (reg < 0) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-smmu500: non-secure write to "
                      "0x%" HWADDR_PRIx "\n", offset);
        return MEMTX_OK;
    }
    if (reg >= smmu_cb(s, 0)) {
        reg -= smmu_cb(s, 0);
        smmu_context_write(s, reg >> PAGE_SHIFT, reg & (PAGE_SIZE - 1), value,
                           size);
        return MEMTX_OK;
    }
    switch (reg) {
    case A_IDR0 ... A_IDR7:
    case A_TLBGSTATUS:
    case NS_BANK + A_TLBGSTATUS:
    case IMPL_TBU_HOLD_ACK:
        return MEMTX_OK;
    case A_GFSR:
    case NS_BANK + A_GFSR:
        s->regs[reg / 4] &= ~value;
        smmu_update_irqs(s);
        return MEMTX_OK;
    case A_GFSRRESTORE:
    case NS_BANK + A_GFSRRESTORE:
        s->regs[reg / 4 - 1] = value;
        smmu_update_irqs(s);
        return MEMTX_OK;
    case A_TLBIVMID:
        smmu_iotlb_inv_vmid(bs, extract32(value, 0, 8));
        smmu_notify_masters(s);
        return MEMTX_OK;
    case A_STLBIALL:
    case A_TLBIALLNSNH:
    case A_TLBIALLH:
        smmu_iotlb_inv_all(bs);
        smmu_notify_masters(s);
        return MEMTX_OK;
    }
    s->regs[reg / 4] = value;
    if (size == 8) {
        s->regs[reg / 4 + 1] = value >> 32;
    }
    if (reg == NS_BANK + A_CR0 ||
        (reg >= GR1_CBAR && reg < GR1_CBFRSYNRA)) {
        smmu_update_irqs(s);
    }
    return MEMTX_OK;
}

static const MemoryRegionOps smmu_ops = {
    .read_with_attrs = smmu_read,
    .write_with_attrs = smmu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 8 },
};

static void smmu_reset_hold(Object *obj, ResetType type)
{
    QcomSmmu500State *s = QCOM_SMMU500(obj);
    uint32_t v;

    memset(s->regs, 0, s->num_regs * sizeof(*s->regs));
    /* All transactions bypass the SMMU */
    s->regs[R_CR0] = R_CR0_CLIENTPD_MASK;
    s->regs[NS_BANK / 4 + R_CR0] = R_CR0_CLIENTPD_MASK;
    v = FIELD_DP32(0, SCR1, NSNUMCBO, s->contexts);
    v = FIELD_DP32(v, SCR1, NSNUMSMRGO, s->stream_groups);
    s->regs[R_SCR1] = FIELD_DP32(v, SCR1, NSNUMIRPTO, s->contexts);

    v = FIELD_DP32(0, IDR0, NUMSMRG, s->stream_groups);
    v = FIELD_DP32(v, IDR0, NUMSIDB, 15);
    v = FIELD_DP32(v, IDR0, BTM, 1);
    v = FIELD_DP32(v, IDR0, NUMIRPT, s->contexts);
    v = FIELD_DP32(v, IDR0, ATOSNS, 1);
    v = FIELD_DP32(v, IDR0, SMS, 1);
    v = FIELD_DP32(v, IDR0, NTS, 1);
    v = FIELD_DP32(v, IDR0, S2TS, 1);
    v = FIELD_DP32(v, IDR0, S1TS, 1);
    s->regs[R_IDR0] = FIELD_DP32(v, IDR0, SES, 1);
    v = FIELD_DP32(0, IDR1, NUMCB, s->contexts);
    v = FIELD_DP32(v, IDR1, NUMSSDNDXB, 15);
    v = FIELD_DP32(v, IDR1, SSDTP, 1);
    s->regs[R_IDR1] = FIELD_DP32(v, IDR1, NUMPAGENDXB, s->page_bits - 1);
    v = FIELD_DP32(0, IDR2, IAS, ADDRESS_SIZE);
    v = FIELD_DP32(v, IDR2, OAS, ADDRESS_SIZE);
    v = FIELD_DP32(v, IDR2, UBS, UPSTREAM_SIZE);
    v = FIELD_DP32(v, IDR2, PTFSV8_4KB, 1);
    v = FIELD_DP32(v, IDR2, PTFSV8_16KB, 1);
    s->regs[R_IDR2] = FIELD_DP32(v, IDR2, PTFSV8_64KB, 1);
    s->regs[R_IDR7] = FIELD_DP32(FIELD_DP32(0, IDR7, MAJOR, 2),
                                 IDR7, MINOR, 1);
}

static void smmu_realize(DeviceState *dev, Error **errp)
{
    QcomSmmu500State *s = QCOM_SMMU500(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    QcomSmmu500Class *c = QCOM_SMMU500_GET_CLASS(dev);
    Error *local_err = NULL;

    if (!s->contexts || s->contexts > QCOM_SMMU500_MAX_CBS ||
        !s->stream_groups || s->stream_groups > 128 ||
        s->page_bits < 3 || s->page_bits > 8 ||
        s->contexts > 1 << s->page_bits) {
        error_setg(errp, "invalid size");
        return;
    }
    c->parent_realize(dev, &local_err);
    if (local_err) {
        error_propagate(errp, local_err);
        return;
    }
    s->num_regs = (2 << (s->page_bits + PAGE_SHIFT)) / 4;
    s->regs = g_new0(uint32_t, s->num_regs);
    s->masters = g_ptr_array_new();
    memory_region_init_io(&s->iomem, OBJECT(s), &smmu_ops, s,
                          TYPE_QCOM_SMMU500, s->num_regs * 4);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    for (int i = 0; i < s->contexts; i++) {
        sysbus_init_irq(sbd, &s->cb_irq[i]);
    }
}

static const VMStateDescription vmstate_smmu = {
    .name = TYPE_QCOM_SMMU500,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_VARRAY_UINT32(regs, QcomSmmu500State, num_regs, 0,
                              vmstate_info_uint32, uint32_t),
        VMSTATE_END_OF_LIST()
    },
};

static const Property smmu_properties[] = {
    DEFINE_PROP_UINT8("contexts", QcomSmmu500State, contexts, 8),
    DEFINE_PROP_UINT8("stream-groups", QcomSmmu500State, stream_groups, 128),
    DEFINE_PROP_UINT8("page-bits", QcomSmmu500State, page_bits, 3),
};

static void smmu_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    SMMUBaseClass *sbc = ARM_SMMU_CLASS(klass);
    QcomSmmu500Class *c = QCOM_SMMU500_CLASS(klass);

    dc->desc = "Arm MMU-500 in Qualcomm SoCs";
    dc->vmsd = &vmstate_smmu;
    sbc->platform = true;
    device_class_set_parent_realize(dc, smmu_realize, &c->parent_realize);
    device_class_set_props(dc, smmu_properties);
    rc->phases.hold = smmu_reset_hold;
}

static void smmu_memory_region_class_init(ObjectClass *klass, const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(klass);

    imrc->translate = smmu_master_translate;
    imrc->attrs_to_index = smmu_master_attrs_to_index;
}

static const TypeInfo smmu_types[] = {
    {
        .name = TYPE_QCOM_SMMU500,
        .parent = TYPE_ARM_SMMU,
        .instance_size = sizeof(QcomSmmu500State),
        .class_size = sizeof(QcomSmmu500Class),
        .class_init = smmu_class_init,
    }, {
        .name = TYPE_QCOM_SMMU500_MEMORY_REGION,
        .parent = TYPE_IOMMU_MEMORY_REGION,
        .class_init = smmu_memory_region_class_init,
    },
};
DEFINE_TYPES(smmu_types)
