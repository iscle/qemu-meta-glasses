/*
 * Qualcomm always-on processor (AOP)
 *
 * A Cortex-M3 which manages the power, the clocks and the regulators of the
 * SoC on behalf of the other processors. It executes the AOP firmware, which
 * a boot loader places in the memories of the always-on subsystem.
 *
 * The core sees the SoC through windows, which put every target into the
 * region of the ARMv7-M memory map that has the right attributes. Their
 * places were taken from the addresses which the firmware uses.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/cpu.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_aop.h"
#include "migration/vmstate.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/cpu.h"
#include "trace.h"

static const struct {
    hwaddr local;
    hwaddr system;
    hwaddr size;
} aop_windows[QCOM_AOP_NUM_WINDOWS] = {
    /* The always-on subsystem */
    { 0x00000000, 0x0b000000, 64 * MiB },
    { 0x60000000, 0x00000000, 512 * MiB },
    { 0x80000000, 0x80000000, 256 * MiB },
    { 0x90000000, 0x20000000, 256 * MiB },
};

static void aop_release(void *opaque, int n, int level)
{
    QcomAopState *s = opaque;
    ARMCPU *cpu = s->armv7m.cpu;

    if (!level || s->released) {
        return;
    }
    s->released = true;
    trace_qcom_aop_release();
    arm_set_cpu_on_and_reset(arm_cpu_mp_affinity(cpu));
}

static void aop_reset_hold(Object *obj, ResetType type)
{
    QCOM_AOP(obj)->released = false;
}

static void aop_reset_exit(Object *obj, ResetType type)
{
    QcomAopState *s = QCOM_AOP(obj);

    /*
     * Nothing else resets the core. It stays off until its release, because
     * of its start-powered-off property.
     */
    if (s->armv7m.cpu) {
        cpu_reset(CPU(s->armv7m.cpu));
    }
}

static void aop_init(Object *obj)
{
    QcomAopState *s = QCOM_AOP(obj);

    object_initialize_child(obj, "cluster", &s->cluster, TYPE_CPU_CLUSTER);
    object_initialize_child(OBJECT(&s->cluster), "armv7m", &s->armv7m,
                            TYPE_ARMV7M);
    s->clk = qdev_init_clock_in(DEVICE(obj), "clk", NULL, NULL, 0);
    qdev_init_gpio_in_named(DEVICE(obj), aop_release, "release", 1);
}

static void aop_realize(DeviceState *dev, Error **errp)
{
    QcomAopState *s = QCOM_AOP(dev);
    DeviceState *armv7m = DEVICE(&s->armv7m);

    if (!s->memory) {
        error_setg(errp, "memory property was not set");
        return;
    }
    memory_region_init(&s->view, OBJECT(dev), "aop.view", 4 * GiB);
    for (int i = 0; i < QCOM_AOP_NUM_WINDOWS; i++) {
        memory_region_init_alias(&s->window[i], OBJECT(dev), "aop.window[*]",
                                 s->memory, aop_windows[i].system,
                                 aop_windows[i].size);
        memory_region_add_subregion(&s->view, aop_windows[i].local,
                                    &s->window[i]);
    }

    qdev_connect_clock_in(armv7m, "cpuclk", s->clk);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m3"));
    qdev_prop_set_uint32(armv7m, "num-irq", QCOM_AOP_NUM_IRQS);
    qdev_prop_set_bit(armv7m, "start-powered-off", true);
    object_property_set_link(OBJECT(armv7m), "memory", OBJECT(&s->view),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(armv7m), errp)) {
        return;
    }
    /* The interrupt inputs exist from here on */
    qdev_pass_gpios(armv7m, dev, NULL);

    /* This looks for the CPU, which was created just now */
    qdev_prop_set_uint32(DEVICE(&s->cluster), "cluster-id", s->cluster_id);
    qdev_realize(DEVICE(&s->cluster), NULL, errp);
}

static const VMStateDescription vmstate_aop = {
    .name = TYPE_QCOM_AOP,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_CLOCK(clk, QcomAopState),
        VMSTATE_BOOL(released, QcomAopState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property aop_properties[] = {
    DEFINE_PROP_LINK("memory", QcomAopState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("cluster-id", QcomAopState, cluster_id, 1),
};

static void aop_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm always-on processor";
    dc->realize = aop_realize;
    dc->vmsd = &vmstate_aop;
    rc->phases.hold = aop_reset_hold;
    rc->phases.exit = aop_reset_exit;
    device_class_set_props(dc, aop_properties);
}

static const TypeInfo aop_types[] = {
    {
        .name = TYPE_QCOM_AOP,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomAopState),
        .instance_init = aop_init,
        .class_init = aop_class_init,
    },
};
DEFINE_TYPES(aop_types)
