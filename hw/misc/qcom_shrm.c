/*
 * Qualcomm SHRM, the microcontroller of the DRAM subsystem
 *
 * An RV32IMC core with SiFive's core local interrupt controller (CLIC,
 * version 0) and timer, which runs firmware loaded by the application
 * processor. It takes part in the initialisation of the DRAM and carries out
 * frequency changes at run time.
 *
 * The core starts when its reset is released ("run" input) and reports when
 * it waits for an interrupt ("wfi" output).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_shrm.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

/* Memory map as seen by the core */
#define MAP_CODE                0x00200000
#define MAP_DATA                0x00400000
#define MAP_PERIPH              0x00c00000
#define MAP_CLINT               0x01000000
#define MAP_CLIC                0x01800000

#define XO_HZ                   19200000

/* Core local interruptor */
#define CLINT_MSIP              0x0000
#define CLINT_MTIMECMP          0x4000
#define CLINT_MTIME             0xbff8
#define IRQ_SOFTWARE            3
#define IRQ_TIMER               7

/* CLIC: one byte per interrupt in each of the first three arrays */
#define CLIC_IP                 0x000
#define CLIC_IE                 0x400
#define CLIC_CTL                0x800
#define CLIC_CFG                0xc00
#define   CFG_NLBITS(cfg)       extract32(cfg, 1, 4)

/* Interrupt fields of mcause in CLIC mode */
#define MCAUSE_MPP              (3 << 28)
#define MCAUSE_MPIE             BIT(27)
#define MCAUSE_MPIL_SHIFT       16

#define CSR_MTVT                0x307
#define CSR_MINTSTATUS          0x346

/*
 * Peripheral block private to the core. The message of the application
 * processor is at PERIPH_MSG, written through the DRAM subsystem's registers.
 */
#define PERIPH_MSG              0x18000
#define PERIPH_TIMER1           0x31000
#define PERIPH_TIMER2           0x32000
#define TIMER_COUNT_LO          0x0
#define TIMER_COUNT_HI          0x4

static uint64_t shrm_mtime(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), XO_HZ,
                    NANOSECONDS_PER_SECOND);
}

static void shrm_kick(QcomShrmState *s)
{
    s->core.irq_check = true;
    if (s->running) {
        rv32_core_kick(&s->core, s->timer);
    }
}

static bool shrm_irq_pending(QcomShrmState *s, unsigned irq)
{
    switch (irq) {
    case IRQ_SOFTWARE:
        return s->msip & 1;
    case IRQ_TIMER:
        return shrm_mtime() >= s->mtimecmp;
    default:
        return s->clic_ip[irq];
    }
}

static uint8_t shrm_irq_level(QcomShrmState *s, unsigned irq)
{
    unsigned nlbits = MIN(CFG_NLBITS(s->clic_cfg), 8);

    /* Bits below the level field read as ones */
    return s->clic_ctl[irq] | (0xff >> nlbits);
}

static void shrm_check_irq(RV32Core *c)
{
    QcomShrmState *s = c->opaque;
    int best = -1;
    uint32_t vector;

    for (unsigned i = 0; i < SHRM_NUM_IRQS; i++) {
        if (s->clic_ie[i] && shrm_irq_pending(s, i) &&
            (best < 0 || s->clic_ctl[i] >= s->clic_ctl[best])) {
            best = i;
        }
    }
    if (best < 0 || shrm_irq_level(s, best) <= s->level) {
        return;
    }
    if (c->wfi) {
        c->wfi = false;
        qemu_set_irq(s->wfi_out, 0);
    }
    if (!(c->mstatus & RV32_MSTATUS_MIE)) {
        return;
    }

    trace_qcom_shrm_irq(best, c->pc);
    c->mepc = c->pc;
    c->mcause = RV32_MCAUSE_INT | MCAUSE_MPP | MCAUSE_MPIE |
                (s->level << MCAUSE_MPIL_SHIFT) | best;
    c->mstatus = RV32_MSTATUS_MPIE;
    s->level = shrm_irq_level(s, best);
    s->clic_ip[best] = 0;
    vector = address_space_ldl_le(&s->as, s->mtvt + best * 4,
                                  MEMTXATTRS_UNSPECIFIED, NULL);
    c->pc = vector & ~1;
}

static void shrm_mret(RV32Core *c)
{
    QcomShrmState *s = c->opaque;

    if (c->mcause & RV32_MCAUSE_INT) {
        s->level = extract32(c->mcause, MCAUSE_MPIL_SHIFT, 8);
    }
}

static bool shrm_csr_read(RV32Core *c, unsigned csr, uint32_t *value)
{
    QcomShrmState *s = c->opaque;

    switch (csr) {
    case CSR_MTVT:
        *value = s->mtvt;
        return true;
    case CSR_MINTSTATUS:
        *value = s->level << 24;
        return true;
    default:
        return false;
    }
}

static bool shrm_csr_write(RV32Core *c, unsigned csr, uint32_t value)
{
    QcomShrmState *s = c->opaque;

    switch (csr) {
    case CSR_MTVT:
        s->mtvt = value & ~63;
        return true;
    case RV32_CSR_MCAUSE:
        c->mcause = value;
        /* The previous interrupt enable is the same bit in both registers */
        c->mstatus = deposit32(c->mstatus, 7, 1, !!(value & MCAUSE_MPIE));
        return true;
    default:
        return false;
    }
}

static const RV32CoreOps shrm_core_ops = {
    .csr_read = shrm_csr_read,
    .csr_write = shrm_csr_write,
    .check_irq = shrm_check_irq,
    .mret = shrm_mret,
};

static void shrm_run(void *opaque)
{
    QcomShrmState *s = opaque;

    if (!s->running) {
        return;
    }
    rv32_core_run(&s->core);
    if (s->core.wfi) {
        qemu_set_irq(s->wfi_out, 1);
        return;
    }
    if (s->running) {
        timer_mod(s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RV32_SLICE_NS);
    }
}

static void shrm_mtimer_update(QcomShrmState *s)
{
    uint64_t now = shrm_mtime();

    if (s->mtimecmp > now && s->mtimecmp - now < (uint64_t)XO_HZ * 3600) {
        timer_mod(s->mtimer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                  muldiv64(s->mtimecmp - now, NANOSECONDS_PER_SECOND, XO_HZ) +
                  1);
    } else {
        timer_del(s->mtimer);
    }
    shrm_kick(s);
}

static void shrm_mtimer_expired(void *opaque)
{
    shrm_kick(opaque);
}

static uint64_t clint_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomShrmState *s = opaque;

    switch (offset) {
    case CLINT_MSIP:
        return s->msip;
    case CLINT_MTIMECMP:
        return extract64(s->mtimecmp, 0, 32);
    case CLINT_MTIMECMP + 4:
        return extract64(s->mtimecmp, 32, 32);
    case CLINT_MTIME:
        return extract64(shrm_mtime(), 0, 32);
    case CLINT_MTIME + 4:
        return extract64(shrm_mtime(), 32, 32);
    default:
        return 0;
    }
}

static void clint_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    QcomShrmState *s = opaque;

    switch (offset) {
    case CLINT_MSIP:
        s->msip = value & 1;
        shrm_kick(s);
        break;
    case CLINT_MTIMECMP:
        s->mtimecmp = deposit64(s->mtimecmp, 0, 32, value);
        shrm_mtimer_update(s);
        break;
    case CLINT_MTIMECMP + 4:
        s->mtimecmp = deposit64(s->mtimecmp, 32, 32, value);
        shrm_mtimer_update(s);
        break;
    }
}

static const MemoryRegionOps clint_ops = {
    .read = clint_read,
    .write = clint_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint8_t *clic_reg(QcomShrmState *s, hwaddr offset)
{
    if (offset == CLIC_CFG) {
        return &s->clic_cfg;
    }
    if ((offset & 0x3ff) >= SHRM_NUM_IRQS) {
        return NULL;
    }
    switch (offset & ~0x3ff) {
    case CLIC_IP:
        return &s->clic_ip[offset & 0x3ff];
    case CLIC_IE:
        return &s->clic_ie[offset & 0x3ff];
    case CLIC_CTL:
        return &s->clic_ctl[offset & 0x3ff];
    default:
        return NULL;
    }
}

static uint64_t clic_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomShrmState *s = opaque;
    uint8_t *reg = clic_reg(s, offset);

    if (offset < CLIC_IP + SHRM_NUM_IRQS) {
        return shrm_irq_pending(s, offset);
    }
    return reg ? *reg : 0;
}

static void clic_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomShrmState *s = opaque;
    uint8_t *reg = clic_reg(s, offset);

    if (reg) {
        *reg = offset < CLIC_CTL ? value & 1 : value;
        shrm_kick(s);
    }
}

static const MemoryRegionOps clic_ops = {
    .read = clic_read,
    .write = clic_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 1 },
};

static uint64_t periph_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomShrmState *s = opaque;

    switch (offset) {
    case PERIPH_TIMER1 + TIMER_COUNT_LO:
    case PERIPH_TIMER2 + TIMER_COUNT_LO:
        return extract64(shrm_mtime(), 0, 32);
    case PERIPH_TIMER1 + TIMER_COUNT_HI:
    case PERIPH_TIMER2 + TIMER_COUNT_HI:
        return extract64(shrm_mtime(), 32, 24);
    default:
        return s->periph_regs[offset / 4];
    }
}

static void periph_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    QcomShrmState *s = opaque;

    s->periph_regs[offset / 4] = value;
}

static const MemoryRegionOps periph_ops = {
    .read = periph_read,
    .write = periph_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

void qcom_shrm_set_message(QcomShrmState *s, uint32_t message)
{
    s->periph_regs[PERIPH_MSG / 4] = message;
}

static void shrm_set_irq(void *opaque, int n, int level)
{
    QcomShrmState *s = opaque;

    /* Edge triggered: the firmware does not acknowledge requests */
    if (level && !extract32(s->irq_level, n, 1)) {
        s->clic_ip[n] = 1;
        shrm_kick(s);
    }
    s->irq_level = deposit32(s->irq_level, n, 1, !!level);
}

static void shrm_hart_reset(QcomShrmState *s)
{
    rv32_core_reset(&s->core, MAP_CODE);
    s->mtimecmp = UINT64_MAX;
    s->mtvt = 0;
    s->msip = 0;
    s->level = 0;
    s->clic_cfg = 0;
    memset(s->clic_ip, 0, sizeof(s->clic_ip));
    memset(s->clic_ie, 0, sizeof(s->clic_ie));
    memset(s->clic_ctl, 0, sizeof(s->clic_ctl));
    timer_del(s->timer);
    timer_del(s->mtimer);
    qemu_set_irq(s->wfi_out, 0);
}

static void shrm_set_run(void *opaque, int n, int level)
{
    QcomShrmState *s = opaque;

    if (s->running == !!level) {
        return;
    }
    trace_qcom_shrm_run(level);
    s->running = level;
    shrm_hart_reset(s);
    if (level) {
        shrm_kick(s);
    }
}

static void shrm_reset(DeviceState *dev)
{
    QcomShrmState *s = QCOM_SHRM(dev);

    s->running = false;
    s->irq_level = 0;
    memset(s->periph_regs, 0, sizeof(s->periph_regs));
    shrm_hart_reset(s);
}

static void shrm_realize(DeviceState *dev, Error **errp)
{
    QcomShrmState *s = QCOM_SHRM(dev);
    Object *obj = OBJECT(dev);

    if (!s->memory || !s->code || !s->data) {
        error_setg(errp, "memory links not set");
        return;
    }
    memory_region_init(&s->container, obj, "shrm.container", 4 * GiB);
    memory_region_init_alias(&s->system_alias, obj, "shrm.system", s->memory,
                             0, 4 * GiB);
    memory_region_add_subregion_overlap(&s->container, 0, &s->system_alias, -1);
    memory_region_init_alias(&s->code_alias, obj, "shrm.map.code", s->code, 0,
                             memory_region_size(s->code));
    memory_region_add_subregion(&s->container, MAP_CODE, &s->code_alias);
    memory_region_init_alias(&s->data_alias, obj, "shrm.map.data", s->data, 0,
                             memory_region_size(s->data));
    memory_region_add_subregion(&s->container, MAP_DATA, &s->data_alias);
    memory_region_add_subregion(&s->container, MAP_PERIPH, &s->periph);
    memory_region_add_subregion(&s->container, MAP_CLINT, &s->clint);
    memory_region_add_subregion(&s->container, MAP_CLIC, &s->clic);
    address_space_init(&s->as, &s->container, "shrm");

    s->core.ops = &shrm_core_ops;
    s->core.opaque = s;
    s->core.as = &s->as;
    s->core.name = TYPE_QCOM_SHRM;
    s->core.freq_hz = s->freq_hz;
}

static void shrm_init(Object *obj)
{
    QcomShrmState *s = QCOM_SHRM(obj);

    memory_region_init_io(&s->periph, obj, &periph_ops, s, "shrm.periph",
                          SHRM_PERIPH_SIZE);
    memory_region_init_io(&s->clint, obj, &clint_ops, s, "shrm.clint",
                          0x10000);
    memory_region_init_io(&s->clic, obj, &clic_ops, s, "shrm.clic", 0x1000);

    qdev_init_gpio_in(DEVICE(obj), shrm_set_irq, SHRM_NUM_IRQS);
    qdev_init_gpio_in_named(DEVICE(obj), shrm_set_run, "run", 1);
    qdev_init_gpio_out_named(DEVICE(obj), &s->wfi_out, "wfi", 1);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, shrm_run, s);
    s->mtimer = timer_new_ns(QEMU_CLOCK_VIRTUAL, shrm_mtimer_expired, s);
}

static void shrm_finalize(Object *obj)
{
    QcomShrmState *s = QCOM_SHRM(obj);

    timer_free(s->timer);
    timer_free(s->mtimer);
}

static const VMStateDescription vmstate_shrm = {
    .name = TYPE_QCOM_SHRM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(core, QcomShrmState, 1, vmstate_rv32_core, RV32Core),
        VMSTATE_TIMER_PTR(timer, QcomShrmState),
        VMSTATE_TIMER_PTR(mtimer, QcomShrmState),
        VMSTATE_UINT32_ARRAY(periph_regs, QcomShrmState, SHRM_PERIPH_SIZE / 4),
        VMSTATE_UINT32(irq_level, QcomShrmState),
        VMSTATE_UINT64(mtimecmp, QcomShrmState),
        VMSTATE_UINT32(mtvt, QcomShrmState),
        VMSTATE_UINT32(msip, QcomShrmState),
        VMSTATE_UINT8(level, QcomShrmState),
        VMSTATE_UINT8(clic_cfg, QcomShrmState),
        VMSTATE_UINT8_ARRAY(clic_ip, QcomShrmState, SHRM_NUM_IRQS),
        VMSTATE_UINT8_ARRAY(clic_ie, QcomShrmState, SHRM_NUM_IRQS),
        VMSTATE_UINT8_ARRAY(clic_ctl, QcomShrmState, SHRM_NUM_IRQS),
        VMSTATE_BOOL(running, QcomShrmState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property shrm_properties[] = {
    DEFINE_PROP_LINK("memory", QcomShrmState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("code", QcomShrmState, code, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("data", QcomShrmState, data, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("clock-frequency", QcomShrmState, freq_hz, 200000000),
};

static void shrm_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm SHRM";
    dc->realize = shrm_realize;
    dc->vmsd = &vmstate_shrm;
    device_class_set_legacy_reset(dc, shrm_reset);
    device_class_set_props(dc, shrm_properties);
}

static const TypeInfo shrm_types[] = {
    {
        .name = TYPE_QCOM_SHRM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomShrmState),
        .instance_init = shrm_init,
        .instance_finalize = shrm_finalize,
        .class_init = shrm_class_init,
    },
};
DEFINE_TYPES(shrm_types)
