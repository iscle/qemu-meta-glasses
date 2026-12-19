/*
 * Qualcomm MPM sleep counter: free-running always-on 32768 Hz counter
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/sysbus.h"
#include "hw/misc/qcom_simple.h"

#define SLEEP_CLK_HZ 32768

OBJECT_DECLARE_SIMPLE_TYPE(QcomSleepCounterState, QCOM_SLEEP_COUNTER)

struct QcomSleepCounterState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
};

static uint64_t qcom_sleep_counter_read(void *opaque, hwaddr offset,
                                        unsigned size)
{
    uint64_t ticks = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL),
                              SLEEP_CLK_HZ, NANOSECONDS_PER_SECOND);

    return offset == 0 ? (uint32_t)ticks : 0;
}

static void qcom_sleep_counter_write(void *opaque, hwaddr offset,
                                     uint64_t value, unsigned size)
{
    /* the counter is read-only */
}

static const MemoryRegionOps qcom_sleep_counter_ops = {
    .read = qcom_sleep_counter_read,
    .write = qcom_sleep_counter_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void qcom_sleep_counter_init(Object *obj)
{
    QcomSleepCounterState *s = QCOM_SLEEP_COUNTER(obj);

    memory_region_init_io(&s->iomem, obj, &qcom_sleep_counter_ops, s,
                          TYPE_QCOM_SLEEP_COUNTER, 0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const TypeInfo qcom_sleep_counter_types[] = {
    {
        .name = TYPE_QCOM_SLEEP_COUNTER,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomSleepCounterState),
        .instance_init = qcom_sleep_counter_init,
    },
};
DEFINE_TYPES(qcom_sleep_counter_types)
