/*
 * Qualcomm CPUCP, the microcontroller that manages the application processors
 *
 * An RV32IMC core with fixed vectors, as the Zero-riscy core has them, and a
 * simple interrupt controller. It runs firmware from the tightly coupled
 * memory and DRAM, which controls the frequencies and voltages of the CPUs.
 * Other software talks to it with SCMI messages in the memory and a doorbell.
 *
 * There is no public documentation. The registers are known from the firmware.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_cpucp.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Vectors of the core, relative to mtvec */
#define VECTOR_EXTERNAL_IRQ     0x2c
#define VECTOR_RESET            0x80
#define VECTOR_ILLEGAL          0x84
#define VECTOR_ECALL            0x88
#define VECTOR_BUS_ERROR        0x8c

#define CSR_MESTATUS            0x7c0
#define   MESTATUS_MPIE         BIT(3)
#define CSR_SCRATCH0            0xbf0
#define CSR_SCRATCH7            0xbf7

/* Registers private to the core */
#define PRIVATE_BASE            0xe0008000
#define IRQ_PRIORITY            0x000c  /* a byte for each */
#define IRQ_ENABLE              0x002c
#define IRQ_PENDING             0x0030
#define IRQ_CLAIM               0x0034  /* number + 1, or 0; write: done */

/* Control registers */
#define CTRL_RUN                0x0000
#define   RUN_CLOCK             BIT(0)
#define   RUN_FETCH             BIT(1)
#define CTRL_SOFT_IRQ           0x0018
#define   SOFT_IRQ_ENABLE       BIT(0)
#define   SOFT_IRQ_PENDING      BIT(1)
#define SOFT_IRQ                31

/* Bits of the doorbell register */
#define DOORBELL_SECURE         BIT(28)
#define DOORBELL_SECURE_IRQ     6

static void cpucp_kick(QcomCpucpState *s)
{
    s->core.irq_check = true;
    if (s->running) {
        rv32_core_kick(&s->core, s->timer);
    }
}

static uint32_t cpucp_pending(QcomCpucpState *s)
{
    const uint32_t soft = SOFT_IRQ_ENABLE | SOFT_IRQ_PENDING;
    uint32_t pending = s->irq_level | s->irq_latched;

    if ((s->ctrl_regs[CTRL_SOFT_IRQ / 4] & soft) == soft) {
        pending |= BIT(SOFT_IRQ);
    }
    return pending;
}

static unsigned cpucp_priority(QcomCpucpState *s, unsigned irq)
{
    return extract32(s->private_regs[(IRQ_PRIORITY + irq) / 4], irq % 4 * 8, 8);
}

/* The enabled and pending interrupt with the highest priority, or -1 */
static int cpucp_best_irq(QcomCpucpState *s)
{
    uint32_t pending = cpucp_pending(s) & s->private_regs[IRQ_ENABLE / 4];
    int best = -1;

    if (s->irq_active) {
        return -1;
    }
    for (int i = 0; i < CPUCP_NUM_IRQS; i++) {
        if (extract32(pending, i, 1) &&
            (best < 0 || cpucp_priority(s, i) > cpucp_priority(s, best))) {
            best = i;
        }
    }
    return best;
}

static void cpucp_check_irq(RV32Core *c)
{
    QcomCpucpState *s = c->opaque;

    if (cpucp_best_irq(s) < 0) {
        return;
    }
    c->wfi = false;
    if (!(c->mstatus & RV32_MSTATUS_MIE)) {
        return;
    }
    trace_qcom_cpucp_irq(cpucp_best_irq(s), c->pc);
    c->mepc = c->pc;
    c->mcause = RV32_MCAUSE_INT | 11;
    c->mstatus = RV32_MSTATUS_MPIE;
    c->pc = (c->mtvec & ~0xff) + VECTOR_EXTERNAL_IRQ;
}

static uint32_t cpucp_exception_vector(RV32Core *c, uint32_t cause)
{
    uint32_t base = c->mtvec & ~0xff;

    switch (cause) {
    case RV32_EXCP_ECALL_M:
        return base + VECTOR_ECALL;
    case RV32_EXCP_LOAD_FAULT:
    case RV32_EXCP_STORE_FAULT:
    case RV32_EXCP_INSN_FAULT:
        return base + VECTOR_BUS_ERROR;
    default:
        return base + VECTOR_ILLEGAL;
    }
}

static bool cpucp_csr_read(RV32Core *c, unsigned csr, uint32_t *value)
{
    QcomCpucpState *s = c->opaque;

    switch (csr) {
    case CSR_MESTATUS:
        *value = c->mstatus & RV32_MSTATUS_MPIE ? MESTATUS_MPIE : 0;
        return true;
    case CSR_SCRATCH0 ... CSR_SCRATCH7:
        *value = s->scratch[csr - CSR_SCRATCH0];
        return true;
    default:
        return false;
    }
}

static bool cpucp_csr_write(RV32Core *c, unsigned csr, uint32_t value)
{
    QcomCpucpState *s = c->opaque;

    switch (csr) {
    case CSR_MESTATUS:
        c->mstatus = (c->mstatus & ~RV32_MSTATUS_MPIE) |
                     (value & MESTATUS_MPIE ? RV32_MSTATUS_MPIE : 0);
        return true;
    case CSR_SCRATCH0 ... CSR_SCRATCH7:
        s->scratch[csr - CSR_SCRATCH0] = value;
        return true;
    default:
        return false;
    }
}

static const RV32CoreOps cpucp_core_ops = {
    .csr_read = cpucp_csr_read,
    .csr_write = cpucp_csr_write,
    .check_irq = cpucp_check_irq,
    .exception_vector = cpucp_exception_vector,
};

static void cpucp_run(void *opaque)
{
    QcomCpucpState *s = opaque;

    if (!s->running) {
        return;
    }
    rv32_core_run(&s->core);
    if (s->running && !s->core.wfi) {
        timer_mod(s->timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + RV32_SLICE_NS);
    }
}

static uint64_t private_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomCpucpState *s = opaque;
    int irq;

    switch (offset) {
    case IRQ_PENDING:
        return cpucp_pending(s);
    case IRQ_CLAIM:
        irq = cpucp_best_irq(s);
        if (irq >= 0) {
            s->irq_latched &= ~BIT(irq);
            s->irq_active = irq + 1;
        }
        return s->irq_active;
    default:
        return s->private_regs[offset / 4];
    }
}

static void private_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    QcomCpucpState *s = opaque;

    switch (offset) {
    case IRQ_PENDING:
        break;
    case IRQ_CLAIM:
        s->irq_active = 0;
        break;
    default:
        s->private_regs[offset / 4] = value;
        break;
    }
    s->core.irq_check = true;
}

static const MemoryRegionOps private_ops = {
    .read = private_read,
    .write = private_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void cpucp_core_reset(QcomCpucpState *s)
{
    rv32_core_reset(&s->core, VECTOR_RESET);
    memset(s->private_regs, 0, sizeof(s->private_regs));
    memset(s->scratch, 0, sizeof(s->scratch));
    s->irq_latched = 0;
    s->irq_active = 0;
    timer_del(s->timer);
}

static void cpucp_update_run(QcomCpucpState *s)
{
    const uint32_t mask = RUN_CLOCK | RUN_FETCH;
    bool run = (s->ctrl_regs[CTRL_RUN / 4] & mask) == mask;

    if (run == s->running) {
        return;
    }
    trace_qcom_cpucp_run(run);
    s->running = run;
    if (run) {
        cpucp_core_reset(s);
        cpucp_kick(s);
    } else {
        timer_del(s->timer);
    }
}

static uint64_t ctrl_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomCpucpState *s = opaque;

    return s->ctrl_regs[offset / 4];
}

static void ctrl_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomCpucpState *s = opaque;

    s->ctrl_regs[offset / 4] = value;
    if (offset == CTRL_RUN) {
        cpucp_update_run(s);
    } else if (offset == CTRL_SOFT_IRQ) {
        cpucp_kick(s);
    }
}

static const MemoryRegionOps ctrl_ops = {
    .read = ctrl_read,
    .write = ctrl_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t doorbell_read(void *opaque, hwaddr offset, unsigned size)
{
    return 0;
}

static void doorbell_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    QcomCpucpState *s = opaque;

    trace_qcom_cpucp_doorbell(value);
    if (value & DOORBELL_SECURE) {
        s->irq_latched |= BIT(DOORBELL_SECURE_IRQ);
        cpucp_kick(s);
    }
    if (value & ~DOORBELL_SECURE) {
        qemu_log_mask(LOG_UNIMP, "%s: unknown doorbell 0x%" PRIx64 "\n",
                      TYPE_QCOM_CPUCP, value);
    }
}

static const MemoryRegionOps doorbell_ops = {
    .read = doorbell_read,
    .write = doorbell_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void cpucp_set_irq(void *opaque, int n, int level)
{
    QcomCpucpState *s = opaque;

    s->irq_level = deposit32(s->irq_level, n, 1, !!level);
    if (level) {
        cpucp_kick(s);
    }
}

static void cpucp_reset(DeviceState *dev)
{
    QcomCpucpState *s = QCOM_CPUCP(dev);

    s->running = false;
    memset(s->ctrl_regs, 0, sizeof(s->ctrl_regs));
    cpucp_core_reset(s);
}

static void cpucp_realize(DeviceState *dev, Error **errp)
{
    QcomCpucpState *s = QCOM_CPUCP(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    Object *obj = OBJECT(dev);

    if (!s->memory) {
        error_setg(errp, "property 'memory' must be set");
        return;
    }
    if (!memory_region_init_ram(&s->tcm, obj, "cpucp.tcm", CPUCP_TCM_SIZE,
                                errp)) {
        return;
    }
    sysbus_init_mmio(sbd, &s->tcm);
    sysbus_init_mmio(sbd, &s->ctrl);
    sysbus_init_mmio(sbd, &s->doorbell);

    memory_region_init(&s->container, obj, "cpucp.container", 4 * GiB);
    memory_region_init_alias(&s->system_alias, obj, "cpucp.system", s->memory,
                             0, 4 * GiB);
    memory_region_add_subregion_overlap(&s->container, 0, &s->system_alias, -1);
    memory_region_init_alias(&s->tcm_alias, obj, "cpucp.map.tcm", &s->tcm, 0,
                             CPUCP_TCM_SIZE);
    memory_region_add_subregion(&s->container, 0, &s->tcm_alias);
    memory_region_add_subregion(&s->container, PRIVATE_BASE, &s->private);
    address_space_init(&s->as, &s->container, "cpucp");

    s->core.ops = &cpucp_core_ops;
    s->core.opaque = s;
    s->core.as = &s->as;
    s->core.name = TYPE_QCOM_CPUCP;
    s->core.freq_hz = s->freq_hz;
}

static void cpucp_init(Object *obj)
{
    QcomCpucpState *s = QCOM_CPUCP(obj);

    memory_region_init_io(&s->private, obj, &private_ops, s, "cpucp.private",
                          CPUCP_PRIVATE_SIZE);
    memory_region_init_io(&s->ctrl, obj, &ctrl_ops, s, "cpucp.ctrl",
                          CPUCP_CTRL_SIZE);
    memory_region_init_io(&s->doorbell, obj, &doorbell_ops, s,
                          "cpucp.doorbell", 4);
    qdev_init_gpio_in(DEVICE(obj), cpucp_set_irq, CPUCP_NUM_IRQS);
    s->timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, cpucp_run, s);
}

static void cpucp_finalize(Object *obj)
{
    timer_free(QCOM_CPUCP(obj)->timer);
}

static const VMStateDescription vmstate_cpucp = {
    .name = TYPE_QCOM_CPUCP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(core, QcomCpucpState, 1, vmstate_rv32_core, RV32Core),
        VMSTATE_TIMER_PTR(timer, QcomCpucpState),
        VMSTATE_BOOL(running, QcomCpucpState),
        VMSTATE_UINT32_ARRAY(ctrl_regs, QcomCpucpState, CPUCP_CTRL_SIZE / 4),
        VMSTATE_UINT32_ARRAY(private_regs, QcomCpucpState,
                             CPUCP_PRIVATE_SIZE / 4),
        VMSTATE_UINT32(irq_level, QcomCpucpState),
        VMSTATE_UINT32(irq_latched, QcomCpucpState),
        VMSTATE_UINT32(irq_active, QcomCpucpState),
        VMSTATE_UINT32_ARRAY(scratch, QcomCpucpState, 8),
        VMSTATE_END_OF_LIST()
    },
};

static const Property cpucp_properties[] = {
    DEFINE_PROP_LINK("memory", QcomCpucpState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("clock-frequency", QcomCpucpState, freq_hz, 200000000),
};

static void cpucp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm CPUCP";
    dc->realize = cpucp_realize;
    dc->vmsd = &vmstate_cpucp;
    device_class_set_legacy_reset(dc, cpucp_reset);
    device_class_set_props(dc, cpucp_properties);
}

static const TypeInfo cpucp_types[] = {
    {
        .name = TYPE_QCOM_CPUCP,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomCpucpState),
        .instance_init = cpucp_init,
        .instance_finalize = cpucp_finalize,
        .class_init = cpucp_class_init,
    },
};
DEFINE_TYPES(cpucp_types)
