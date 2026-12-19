/*
 * Qualcomm TCSR hardware mutexes
 *
 * Locks between the processors of a chip. A processor writes its non-zero
 * number to take a mutex, which has no effect while another one holds it, and
 * reads the number of the owner back. Writing 0 releases the mutex.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/misc/qcom_tcsr_mutex.h"
#include "migration/vmstate.h"

bool qcom_tcsr_mutex_trylock(QcomTcsrMutexState *s, unsigned n, uint32_t owner)
{
    if (!s->owner[n]) {
        s->owner[n] = owner;
    }
    return s->owner[n] == owner;
}

void qcom_tcsr_mutex_unlock(QcomTcsrMutexState *s, unsigned n)
{
    s->owner[n] = 0;
}

static uint64_t mutex_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomTcsrMutexState *s = opaque;

    if (offset % QCOM_TCSR_MUTEX_STRIDE) {
        qemu_log_mask(LOG_UNIMP, "tcsr-mutex: read of 0x%" HWADDR_PRIx "\n",
                      offset);
        return 0;
    }
    return s->owner[offset / QCOM_TCSR_MUTEX_STRIDE];
}

static void mutex_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    QcomTcsrMutexState *s = opaque;

    if (offset % QCOM_TCSR_MUTEX_STRIDE) {
        qemu_log_mask(LOG_UNIMP, "tcsr-mutex: write of 0x%" HWADDR_PRIx "\n",
                      offset);
        return;
    }
    if (value) {
        qcom_tcsr_mutex_trylock(s, offset / QCOM_TCSR_MUTEX_STRIDE, value);
    } else {
        qcom_tcsr_mutex_unlock(s, offset / QCOM_TCSR_MUTEX_STRIDE);
    }
}

static const MemoryRegionOps mutex_ops = {
    .read = mutex_read,
    .write = mutex_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mutex_reset_enter(Object *obj, ResetType type)
{
    QcomTcsrMutexState *s = QCOM_TCSR_MUTEX(obj);

    memset(s->owner, 0, sizeof(s->owner));
}

static void mutex_init(Object *obj)
{
    QcomTcsrMutexState *s = QCOM_TCSR_MUTEX(obj);

    memory_region_init_io(&s->iomem, obj, &mutex_ops, s, TYPE_QCOM_TCSR_MUTEX,
                          QCOM_TCSR_NUM_MUTEXES * QCOM_TCSR_MUTEX_STRIDE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
}

static const VMStateDescription vmstate_mutex = {
    .name = TYPE_QCOM_TCSR_MUTEX,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(owner, QcomTcsrMutexState, QCOM_TCSR_NUM_MUTEXES),
        VMSTATE_END_OF_LIST()
    },
};

static void mutex_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm TCSR hardware mutexes";
    dc->vmsd = &vmstate_mutex;
    RESETTABLE_CLASS(klass)->phases.enter = mutex_reset_enter;
}

static const TypeInfo mutex_types[] = {
    {
        .name = TYPE_QCOM_TCSR_MUTEX,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomTcsrMutexState),
        .instance_init = mutex_init,
        .class_init = mutex_class_init,
    },
};
DEFINE_TYPES(mutex_types)
