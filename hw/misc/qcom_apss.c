/*
 * Control of the cores in Qualcomm's application processor subsystem (APSS)
 *
 * The first core starts with the SoC. TrustZone gives the others power and
 * takes them out of reset in response to PSCI CPU_ON, after which they run
 * from a common reset vector. This models the last part: switches, clamps and
 * delays before that have no effect. Cores can also power themselves down, and
 * start again from the reset vector when the interrupt controller has an
 * interrupt for them.
 *
 * There is no public documentation. The meaning of registers is from the
 * sequence in TrustZone, which is similar to those for older chips in
 * arch/arm/mach-qcom/platsmp.c in Linux.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/cpu.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_apss.h"
#include "migration/vmstate.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/cpu.h"
#include "target/arm/internals.h"
#include "trace.h"

/* Shared registers */
#define REG_RVBAR_LO            0x01c       /* bits 33:2 of the address */
#define REG_RVBAR_HI            0x020       /* the others */
#define REG_CORES_PRESENT       0x02c

/* Registers of a core */
#define REG_PWR_CTL             0x020
#define   CORE_RESETN           BIT(4)
#define   CORE_PORESETN         BIT(5)
#define   CORE_PWRDUP           BIT(14)
#define   CORE_RUN              (CORE_RESETN | CORE_PORESETN | CORE_PWRDUP)
#define REG_LPM_CTL             0x024
#define   LPM_ENABLE            BIT(0)
#define   LPM_MODE_SHIFT        8

/* Tell the power domain controller whether any core is on */
static void apss_update_off(QcomApssState *s)
{
    bool off = true;

    for (unsigned i = 0; i < s->num_cpus; i++) {
        off &= s->core[i].down ||
               (s->core[i].regs[REG_PWR_CTL / 4] & CORE_RUN) != CORE_RUN;
    }
    qemu_set_irq(s->off, off);
}

static void apss_start_core(QcomApssState *s, unsigned n)
{
    CPUState *cpu = qemu_get_cpu(n);
    uint64_t entry = (uint64_t)s->regs[REG_RVBAR_LO / 4] << 2 |
                     (uint64_t)s->regs[REG_RVBAR_HI / 4] << 34;
    int ret;

    trace_qcom_apss_start_core(n, entry);
    object_property_set_uint(OBJECT(cpu), "rvbar", entry, &error_abort);
    ret = arm_set_cpu_on_and_reset(
        object_property_get_uint(OBJECT(cpu), "mp-affinity", &error_abort));
    if (ret != QEMU_ARM_POWERCTL_RET_SUCCESS) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: core %u is on already\n",
                      TYPE_QCOM_APSS, n);
    }
}

/*
 * A core asks for being powered down by executing WFI. All its state is lost,
 * including that of its timers and of its interface to the interrupt
 * controller. The latter requests that the core wakes up.
 */
static void apss_power_down_core(CPUState *cpu, run_on_cpu_data data)
{
    QcomApssCore *core = data.host_ptr;
    unsigned n = core - core->apss->core;

    if (!core->regs[REG_LPM_CTL / 4]) {
        /* There was a reset in the meantime */
        return;
    }
    trace_qcom_apss_power_down_core(n, core->regs[REG_LPM_CTL / 4]);
    cpu_reset(cpu);
    arm_set_cpu_power_state(ARM_CPU(cpu), PSCI_OFF);
    cpu->halted = 1;
    cpu->exception_index = EXCP_HLT;
    core->down = true;
    apss_update_off(core->apss);
    if (core->wake) {
        core->down = false;
        apss_update_off(core->apss);
        apss_start_core(core->apss, n);
    }
}

static void apss_set_power_down_request(void *opaque, int n, int level)
{
    QcomApssState *s = opaque;

    if (level) {
        async_run_on_cpu(qemu_get_cpu(n), apss_power_down_core,
                         RUN_ON_CPU_HOST_PTR(&s->core[n]));
    }
}

static void apss_set_wake(void *opaque, int n, int level)
{
    QcomApssState *s = opaque;

    s->core[n].wake = level;
    if (level && s->core[n].down) {
        s->core[n].down = false;
        apss_update_off(s);
        apss_start_core(s, n);
    }
}

static uint64_t apss_shared_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomApssState *s = opaque;

    if (offset == REG_CORES_PRESENT) {
        return MAKE_64BIT_MASK(0, s->num_cpus);
    }
    return s->regs[offset / 4];
}

static void apss_shared_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    QcomApssState *s = opaque;

    trace_qcom_apss_shared_write(offset, value);
    s->regs[offset / 4] = value;
}

static const MemoryRegionOps apss_shared_ops = {
    .read = apss_shared_read,
    .write = apss_shared_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t apss_core_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomApssCore *core = opaque;

    return core->regs[offset / 4];
}

static void apss_core_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
    QcomApssCore *core = opaque;
    uint32_t old = core->regs[offset / 4];

    trace_qcom_apss_core_write(core - core->apss->core, offset, value);
    core->regs[offset / 4] = value;
    if (offset == REG_PWR_CTL && (value & CORE_RUN) == CORE_RUN &&
        (old & CORE_RUN) != CORE_RUN) {
        core->down = false;
        apss_update_off(core->apss);
        apss_start_core(core->apss, core - core->apss->core);
    }
}

static const MemoryRegionOps apss_core_ops = {
    .read = apss_core_read,
    .write = apss_core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void apss_reset(DeviceState *dev)
{
    QcomApssState *s = QCOM_APSS(dev);

    memset(s->regs, 0, sizeof(s->regs));
    for (int i = 0; i < s->num_cpus; i++) {
        memset(s->core[i].regs, 0, sizeof(s->core[i].regs));
        s->core[i].down = false;
    }
    s->core[0].regs[REG_PWR_CTL / 4] = CORE_RUN;
}

static void apss_realize(DeviceState *dev, Error **errp)
{
    QcomApssState *s = QCOM_APSS(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (!s->num_cpus || s->num_cpus > QCOM_APSS_MAX_CPUS) {
        error_setg(errp, "num-cpus must be 1 to %d", QCOM_APSS_MAX_CPUS);
        return;
    }
    memory_region_init_io(&s->shared, OBJECT(s), &apss_shared_ops, s,
                          "qcom-apss-shared", QCOM_APSS_SHARED_SIZE);
    memory_region_init(&s->cores, OBJECT(s), "qcom-apss-cores",
                       s->num_cpus * QCOM_APSS_CORE_STRIDE);
    for (int i = 0; i < s->num_cpus; i++) {
        s->core[i].apss = s;
        memory_region_init_io(&s->core[i].iomem, OBJECT(s), &apss_core_ops,
                              &s->core[i], "qcom-apss-core",
                              QCOM_APSS_CORE_SIZE);
        memory_region_add_subregion(&s->cores, i * QCOM_APSS_CORE_STRIDE,
                                    &s->core[i].iomem);
    }
    sysbus_init_mmio(sbd, &s->shared);
    sysbus_init_mmio(sbd, &s->cores);
    qdev_init_gpio_in_named(dev, apss_set_power_down_request,
                            "power-down-request", s->num_cpus);
    qdev_init_gpio_in_named(dev, apss_set_wake, "wake", s->num_cpus);
    qdev_init_gpio_out_named(dev, &s->off, "off", 1);
}

static const VMStateDescription vmstate_core = {
    .name = "qcom-apss-core",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomApssCore, QCOM_APSS_CORE_SIZE / 4),
        VMSTATE_BOOL(wake, QcomApssCore),
        VMSTATE_BOOL(down, QcomApssCore),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_apss = {
    .name = TYPE_QCOM_APSS,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomApssState, QCOM_APSS_SHARED_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(core, QcomApssState, QCOM_APSS_MAX_CPUS, 1,
                             vmstate_core, QcomApssCore),
        VMSTATE_END_OF_LIST()
    },
};

static const Property apss_properties[] = {
    DEFINE_PROP_UINT32("num-cpus", QcomApssState, num_cpus, 1),
};

static void apss_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm APSS core control";
    dc->realize = apss_realize;
    dc->vmsd = &vmstate_apss;
    device_class_set_legacy_reset(dc, apss_reset);
    device_class_set_props(dc, apss_properties);
}

static const TypeInfo apss_types[] = {
    {
        .name = TYPE_QCOM_APSS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomApssState),
        .class_init = apss_class_init,
    },
};
DEFINE_TYPES(apss_types)
