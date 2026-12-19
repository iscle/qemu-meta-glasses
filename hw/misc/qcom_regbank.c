/*
 * Qualcomm register bank: storage for register blocks without behaviour
 *
 * Snapdragon firmware programs a large number of blocks (NoC QoS, XPUs,
 * debug, PHY settings...) whose registers have no effect a software model
 * could show.  A bank keeps what is written so that read-modify-write
 * sequences work, returns documented non-zero reset values, and logs
 * accesses with the program counter under LOG_UNIMP so that a register which
 * does need behaviour is easy to find.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "exec/target_page.h"
#include "hw/core/cpu.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_regbank.h"
#include "accel/tcg/cpu-loop.h"
#include "system/tcg.h"
#include "tcg/insn-start-words.h"

static uint64_t regbank_pc(void)
{
    uint64_t data[INSN_START_WORDS];
    vaddr pc;

    if (!current_cpu) {
        return 0;
    }
    /*
     * Look the instruction up without cpu_restore_state(): the translated
     * code computes addresses relative to the PC of its block and goes on
     * running after this access.
     */
    pc = current_cpu->cc->get_pc(current_cpu);
    if (tcg_enabled() && current_cpu->mem_io_pc &&
        cpu_unwind_state_data(current_cpu, current_cpu->mem_io_pc, data)) {
        pc = deposit64(pc, 0, qemu_target_page_bits(), data[0]);
    }
    return pc;
}

static uint32_t regbank_word(QcomRegBankState *s, hwaddr offset)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->regs,
                                                GUINT_TO_POINTER(offset >> 2)));
}

static void regbank_log(QcomRegBankState *s, bool write, hwaddr offset,
                        uint64_t value, unsigned size)
{
    uint64_t key;

    if (!qemu_loglevel_mask(LOG_UNIMP)) {
        return;
    }
    key = (offset << 1 | write) ^ (value << 32);
    if (key == s->last_key) {
        s->repeat++;
        if (!is_power_of_2(s->repeat) || s->repeat < 1024) {
            return;
        }
    } else {
        s->last_key = key;
        s->repeat = 0;
    }
    qemu_log("%s: %s 0x%08" PRIx64 " size %u value 0x%" PRIx64
             " pc 0x%" PRIx64 " x%" PRIu64 "\n", s->name,
             write ? "write" : "read ", s->iomem.addr + offset, size, value,
             regbank_pc(), s->repeat + 1);
}

static uint64_t regbank_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomRegBankState *s = opaque;
    uint64_t value;

    value = regbank_word(s, offset) >> ((offset & 3) * 8);
    if (size == 8) {
        value |= (uint64_t)regbank_word(s, offset + 4) << 32;
    } else {
        value &= MAKE_64BIT_MASK(0, size * 8);
    }
    regbank_log(s, false, offset, value, size);
    return value;
}

static void regbank_write(void *opaque, hwaddr offset, uint64_t value,
                          unsigned size)
{
    QcomRegBankState *s = opaque;

    regbank_log(s, true, offset, value, size);
    if (size == 8) {
        g_hash_table_insert(s->regs, GUINT_TO_POINTER((offset >> 2) + 1),
                            GUINT_TO_POINTER((uint32_t)(value >> 32)));
        size = 4;
    }
    value = deposit32(regbank_word(s, offset), (offset & 3) * 8, size * 8,
                      value);
    g_hash_table_insert(s->regs, GUINT_TO_POINTER(offset >> 2),
                        GUINT_TO_POINTER((uint32_t)value));
}

static const MemoryRegionOps regbank_ops = {
    .read = regbank_read,
    .write = regbank_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 1, .max_access_size = 8 },
    .valid = { .min_access_size = 1, .max_access_size = 8 },
};

static void regbank_reset(DeviceState *dev)
{
    QcomRegBankState *s = QCOM_REGBANK(dev);

    g_hash_table_remove_all(s->regs);
    for (size_t i = 0; i < s->num_reset; i++) {
        g_hash_table_insert(s->regs,
                            GUINT_TO_POINTER(s->reset[i].offset >> 2),
                            GUINT_TO_POINTER(s->reset[i].value));
    }
    s->last_key = UINT64_MAX;
}

static void regbank_realize(DeviceState *dev, Error **errp)
{
    QcomRegBankState *s = QCOM_REGBANK(dev);

    if (!s->size || !s->name) {
        error_setg(errp, "properties 'name' and 'size' must be set");
        return;
    }
    s->regs = g_hash_table_new(NULL, NULL);
    memory_region_init_io(&s->iomem, OBJECT(s), &regbank_ops, s, s->name,
                          s->size);
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
}

static const Property regbank_properties[] = {
    DEFINE_PROP_UINT64("size", QcomRegBankState, size, 0),
    DEFINE_PROP_STRING("name", QcomRegBankState, name),
};

static void regbank_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm register bank";
    dc->realize = regbank_realize;
    device_class_set_legacy_reset(dc, regbank_reset);
    device_class_set_props(dc, regbank_properties);
}

DeviceState *qcom_regbank_create(Object *parent, const char *name,
                                 hwaddr base, uint64_t size, int priority,
                                 const QcomRegReset *reset, size_t num_reset)
{
    DeviceState *dev = qdev_new(TYPE_QCOM_REGBANK);
    QcomRegBankState *s = QCOM_REGBANK(dev);

    object_property_add_child(parent, name, OBJECT(dev));
    qdev_prop_set_string(dev, "name", name);
    qdev_prop_set_uint64(dev, "size", size);
    s->reset = reset;
    s->num_reset = num_reset;
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(dev), 0, base, priority);
    return dev;
}

static const TypeInfo regbank_types[] = {
    {
        .name = TYPE_QCOM_REGBANK,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomRegBankState),
        .class_init = regbank_class_init,
    },
};
DEFINE_TYPES(regbank_types)
