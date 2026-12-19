/*
 * Qualcomm protected memory (PIMEM)
 *
 * Encrypts and authenticates a part of the DRAM, which TrustZone uses like
 * on-chip memory. Up to four windows follow each other in the address space,
 * each with its own place in the DRAM. The hash tree is in DRAM as well.
 *
 * The cipher is not documented. Data is stored in plain text here, and there
 * are no authentication errors. Keys are accepted, but can't be read back.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_pimem.h"
#include "migration/vmstate.h"

#define PIMEM_VERSION           0x0000
/* Firmware checks for this way to report initialization from 3.1 on */
#define   VERSION_3_1           0x03010000
#define PIMEM_KEY0              0x0004      /* and 7 more */
#define PIMEM_KEY1              0x100c      /* 12 registers */
#define PIMEM_MAX_SIZE          0x0024      /* of all windows */
/* Hash tree in DRAM. The hardware tells where it ends. */
#define PIMEM_TREE_ADDR_HI      0x0028
#define PIMEM_TREE_ADDR_LO      0x002c
#define PIMEM_TREE_END_HI       0x0030
#define PIMEM_TREE_END_LO       0x0034
/* For each of the windows */
#define PIMEM_WIN_ADDR_HI(n)    (0x0038 + (n) * 4)
#define PIMEM_WIN_ADDR_LO(n)    (0x0048 + (n) * 4)
#define PIMEM_WIN_SIZE(n)       (0x0058 + (n) * 4)
#define   WIN_SIZE_MASK         0x07f00000
#define PIMEM_WIN_CMD(n)        (0x0078 + (n) * 4)
#define   CMD_START             BIT(0)
#define   CMD_FLUSH             BIT(1)
#define   CMD_INIT              BIT(3)
#define PIMEM_WIN_STATUS(n)     (0x0098 + (n) * 4)
#define   STATUS_FLUSHED        BIT(0)
#define   STATUS_INIT_DONE      BIT(2)
#define PIMEM_BUSY              0x0100

static void pimem_update_windows(QcomPimemState *s)
{
    hwaddr offset = 0;

    memory_region_transaction_begin();
    for (unsigned n = 0; n < PIMEM_NUM_WINDOWS; n++) {
        hwaddr addr = (hwaddr)(s->regs[PIMEM_WIN_ADDR_HI(n) / 4] & 0xf) << 32 |
                      (s->regs[PIMEM_WIN_ADDR_LO(n) / 4] & ~(MiB - 1));
        hwaddr size = s->regs[PIMEM_WIN_SIZE(n) / 4] & WIN_SIZE_MASK;
        bool valid = size && addr >= s->dram_base &&
                     addr - s->dram_base + size <=
                     memory_region_size(s->dram) &&
                     offset + size <= PIMEM_WINDOW_SIZE;

        memory_region_set_enabled(&s->window[n], valid);
        if (valid) {
            memory_region_set_size(&s->window[n], size);
            memory_region_set_alias_offset(&s->window[n],
                                           addr - s->dram_base);
            memory_region_set_address(&s->window[n], offset);
        } else if (size && addr) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: window %u is invalid\n",
                          __func__, n);
        }
        offset += size;
    }
    memory_region_transaction_commit();
}

/*
 * The layout of the tree is not documented. Firmware reserves 5 MiB for up to
 * 17 MiB of data. This fits a lowest level with a quarter of the size of the
 * data, and an eighth of the previous one for each further level.
 */
static hwaddr pimem_tree_end(QcomPimemState *s)
{
    hwaddr addr = (hwaddr)(s->regs[PIMEM_TREE_ADDR_HI / 4] & 0xf) << 32 |
                  (s->regs[PIMEM_TREE_ADDR_LO / 4] & ~(MiB - 1));
    uint64_t level = (s->regs[PIMEM_MAX_SIZE / 4] & WIN_SIZE_MASK) / 4;

    for (; level >= 64; level /= 8) {
        addr += level;
    }
    return addr;
}

static uint64_t pimem_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPimemState *s = opaque;

    switch (offset) {
    case PIMEM_VERSION:
        return VERSION_3_1;
    case PIMEM_KEY0 ... PIMEM_KEY0 + 0x1f:
    case PIMEM_KEY1 ... PIMEM_KEY1 + 0x2f:
    case PIMEM_BUSY:
        return 0;
    case PIMEM_TREE_END_HI:
        return pimem_tree_end(s) >> 32;
    case PIMEM_TREE_END_LO:
        return (uint32_t)pimem_tree_end(s);
    default:
        return s->regs[offset / 4];
    }
}

static void pimem_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    QcomPimemState *s = opaque;
    uint32_t *status;

    switch (offset) {
    case PIMEM_WIN_CMD(0) ... PIMEM_WIN_CMD(PIMEM_NUM_WINDOWS) - 1:
        status = &s->regs[(offset - PIMEM_WIN_CMD(0) + PIMEM_WIN_STATUS(0)) /
                          4];
        if (value & CMD_START) {
            *status &= ~(STATUS_FLUSHED | STATUS_INIT_DONE);
            pimem_update_windows(s);
        }
        if (value & CMD_INIT) {
            *status |= STATUS_INIT_DONE;
        }
        if (value & CMD_FLUSH) {
            *status |= STATUS_FLUSHED;
        }
        /* All of them are done immediately */
        s->regs[offset / 4] = value & ~(CMD_START | CMD_INIT | CMD_FLUSH);
        break;
    case PIMEM_WIN_SIZE(0) ... PIMEM_WIN_SIZE(PIMEM_NUM_WINDOWS) - 1:
        s->regs[offset / 4] = value;
        /* Windows can shrink while they are in use */
        pimem_update_windows(s);
        break;
    case PIMEM_WIN_STATUS(0) ... PIMEM_WIN_STATUS(PIMEM_NUM_WINDOWS) - 1:
    case PIMEM_TREE_END_HI:
    case PIMEM_TREE_END_LO:
        break;
    default:
        s->regs[offset / 4] = value;
        break;
    }
}

static const MemoryRegionOps pimem_ops = {
    .read = pimem_read,
    .write = pimem_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void pimem_reset(DeviceState *dev)
{
    QcomPimemState *s = QCOM_PIMEM(dev);

    memset(s->regs, 0, sizeof(s->regs));
    pimem_update_windows(s);
}

static int pimem_post_load(void *opaque, int version_id)
{
    pimem_update_windows(opaque);
    return 0;
}

static void pimem_realize(DeviceState *dev, Error **errp)
{
    QcomPimemState *s = QCOM_PIMEM(dev);

    if (!s->dram) {
        error_setg(errp, "dram link not set");
        return;
    }
    for (unsigned n = 0; n < PIMEM_NUM_WINDOWS; n++) {
        g_autofree char *name = g_strdup_printf("pimem.window%u", n);

        memory_region_init_alias(&s->window[n], OBJECT(dev), name, s->dram, 0,
                                 MiB);
        memory_region_set_enabled(&s->window[n], false);
        memory_region_add_subregion(&s->container, n * MiB, &s->window[n]);
    }
}

static void pimem_init(Object *obj)
{
    QcomPimemState *s = QCOM_PIMEM(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &pimem_ops, s, "pimem.regs",
                          PIMEM_REGS_SIZE);
    memory_region_init(&s->container, obj, "pimem", PIMEM_WINDOW_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->container);
}

static const VMStateDescription vmstate_pimem = {
    .name = TYPE_QCOM_PIMEM,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = pimem_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomPimemState, PIMEM_REGS_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property pimem_properties[] = {
    DEFINE_PROP_LINK("dram", QcomPimemState, dram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("dram-base", QcomPimemState, dram_base, 0x80000000),
};

static void pimem_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm protected memory";
    dc->realize = pimem_realize;
    dc->vmsd = &vmstate_pimem;
    device_class_set_legacy_reset(dc, pimem_reset);
    device_class_set_props(dc, pimem_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo pimem_types[] = {
    {
        .name = TYPE_QCOM_PIMEM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomPimemState),
        .instance_init = pimem_init,
        .class_init = pimem_class_init,
    },
};
DEFINE_TYPES(pimem_types)
