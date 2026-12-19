/*
 * Qualcomm SD host controller (SDCC5 and later)
 *
 * A standard SDHCI 3.0 controller with a vendor register block, which holds
 * the delay lines (DLL) and the handshake with the voltage regulators: the
 * controller raises an interrupt when the driver asks for a bus power or
 * signalling voltage change, and software confirms once it has been made.
 *
 * The command queueing engine has its own registers, with a vendor part, and
 * shares the interrupt of the controller.
 *
 * Not modelled: the test bus.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/sd/qcom_sdhci.h"
#include "migration/vmstate.h"

#define HC_POWER_CONTROL        0x29
#define   POWER_ON              BIT(0)
#define HC_SOFTWARE_RESET       0x2f
#define   RESET_ALL             BIT(0)
#define HC_INT_STATUS           0x30
#define   INT_CQE               BIT(14)
#define HC_HOST_CONTROL2        0x3e
#define   HC2_1V8               BIT(3)
#define HC_SIZE                 0x100
#define HC_VERSION              0xfe
#define HC_VERSION_SDCC5        0x7202
#define HC_CAPABILITIES         0x40
#define CAPABILITIES            0x00008007322dc8b2ULL

/* Offsets from the base of the controller */
#define DLL_CONFIG              0x200
#define   DLL_EN                BIT(16)
#define   DLL_RST               BIT(30)
#define   DLL_PDN               BIT(29)
#define DLL_STATUS              0x208
#define   DLL_LOCK              BIT(7)
#define   DDR_DLL_LOCK          BIT(11)
#define VENDOR_CAPABILITIES0    0x21c
#define VENDOR_CAPABILITIES1    0x220
#define PWRCTL_STATUS           0x240
#define PWRCTL_MASK             0x244
#define PWRCTL_CLEAR            0x248
#define PWRCTL_CTL              0x24c
#define   PWR_BUS_OFF           BIT(0)
#define   PWR_BUS_ON            BIT(1)
#define   PWR_IO_LOW            BIT(2)
#define   PWR_IO_HIGH           BIT(3)
#define MCI_VERSION             0x318
#define   MCI_VERSION_5_1       0x6b000000  /* assumed */

#define REG(s, off) ((s)->regs[((off) - QCOM_SDHCI_VENDOR) / 4])

static void qcom_sdhci_update_irq(QcomSdhciState *s)
{
    SDHCIState *hc = &s->sdhci;

    qemu_set_irq(s->irq, s->hc_level ||
                 (s->cqe_level &&
                  (hc->norintstsen & hc->norintsigen & INT_CQE)));
}

static void qcom_sdhci_hc_irq(void *opaque, int n, int level)
{
    QcomSdhciState *s = opaque;

    s->hc_level = level;
    qcom_sdhci_update_irq(s);
}

static void qcom_sdhci_cqe_irq(void *opaque, int n, int level)
{
    QcomSdhciState *s = opaque;

    s->cqe_level = level;
    qcom_sdhci_update_irq(s);
}

static void qcom_sdhci_update_pwr(QcomSdhciState *s)
{
    qemu_set_irq(s->pwr_irq,
                 (REG(s, PWRCTL_STATUS) & REG(s, PWRCTL_MASK)) != 0);
}

static uint64_t qcom_sdhci_hc_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomSdhciState *s = opaque;
    uint64_t val = 0;

    if (offset >= HC_CAPABILITIES && offset < HC_CAPABILITIES + 8) {
        unsigned shift = (offset & 3) * 8;

        /* The vendor copy overrides the capabilities */
        val = REG(s, offset & 4 ? VENDOR_CAPABILITIES1 : VENDOR_CAPABILITIES0);
        return extract64(val, shift, size * 8);
    }
    if (offset == HC_VERSION) {
        return HC_VERSION_SDCC5;
    }
    memory_region_dispatch_read(&s->sdhci.iomem, offset, &val,
                                size_memop(size) | MO_LE,
                                MEMTXATTRS_UNSPECIFIED);
    if (offset == HC_INT_STATUS && s->cqe_level &&
        (s->sdhci.norintstsen & INT_CQE)) {
        val |= INT_CQE;
    }
    return val;
}

static void qcom_sdhci_hc_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    QcomSdhciState *s = opaque;
    bool power = s->sdhci.pwrcon & POWER_ON;
    bool low = s->sdhci.hostctl2 & HC2_1V8;

    if (offset <= HC_SOFTWARE_RESET && offset + size > HC_SOFTWARE_RESET &&
        (value >> (HC_SOFTWARE_RESET - offset) * 8 & RESET_ALL)) {
        cqhci_reset(&s->cqhci);
    }
    memory_region_dispatch_write(&s->sdhci.iomem, offset, value,
                                 size_memop(size) | MO_LE,
                                 MEMTXATTRS_UNSPECIFIED);

    if (power != !!(s->sdhci.pwrcon & POWER_ON)) {
        REG(s, PWRCTL_STATUS) |= power ? PWR_BUS_OFF : PWR_BUS_ON;
    }
    if (low != !!(s->sdhci.hostctl2 & HC2_1V8)) {
        REG(s, PWRCTL_STATUS) |= low ? PWR_IO_HIGH : PWR_IO_LOW;
    }
    qcom_sdhci_update_pwr(s);
    qcom_sdhci_update_irq(s);
}

static const MemoryRegionOps qcom_sdhci_hc_ops = {
    .read = qcom_sdhci_hc_read,
    .write = qcom_sdhci_hc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t qcom_sdhci_vendor_read(void *opaque, hwaddr offset,
                                       unsigned size)
{
    QcomSdhciState *s = opaque;
    uint32_t dll = REG(s, DLL_CONFIG);

    offset += QCOM_SDHCI_VENDOR;
    switch (offset) {
    case DLL_STATUS:
        if ((dll & DLL_EN) && !(dll & (DLL_RST | DLL_PDN))) {
            return DLL_LOCK | DDR_DLL_LOCK;
        }
        return 0;
    case PWRCTL_CLEAR:
        return 0;
    default:
        return REG(s, offset);
    }
}

static void qcom_sdhci_vendor_write(void *opaque, hwaddr offset,
                                    uint64_t value, unsigned size)
{
    QcomSdhciState *s = opaque;

    offset += QCOM_SDHCI_VENDOR;
    switch (offset) {
    case DLL_STATUS:
    case PWRCTL_STATUS:
    case MCI_VERSION:
        break;
    case PWRCTL_CLEAR:
        REG(s, PWRCTL_STATUS) &= ~value;
        break;
    default:
        REG(s, offset) = value;
        break;
    }
    qcom_sdhci_update_pwr(s);
}

static const MemoryRegionOps qcom_sdhci_vendor_ops = {
    .read = qcom_sdhci_vendor_read,
    .write = qcom_sdhci_vendor_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static uint64_t qcom_sdhci_cqe_vendor_read(void *opaque, hwaddr offset,
                                           unsigned size)
{
    QcomSdhciState *s = opaque;

    return s->cqe_regs[offset / 4];
}

static void qcom_sdhci_cqe_vendor_write(void *opaque, hwaddr offset,
                                        uint64_t value, unsigned size)
{
    QcomSdhciState *s = opaque;

    s->cqe_regs[offset / 4] = value;
}

static const MemoryRegionOps qcom_sdhci_cqe_vendor_ops = {
    .read = qcom_sdhci_cqe_vendor_read,
    .write = qcom_sdhci_cqe_vendor_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void qcom_sdhci_reset(DeviceState *dev)
{
    QcomSdhciState *s = QCOM_SDHCI(dev);

    memset(s->cqe_regs, 0, sizeof(s->cqe_regs));

    memset(s->regs, 0, sizeof(s->regs));
    REG(s, DLL_CONFIG) = DLL_PDN;
    REG(s, VENDOR_CAPABILITIES0) = extract64(CAPABILITIES, 0, 32);
    REG(s, VENDOR_CAPABILITIES1) = extract64(CAPABILITIES, 32, 32);
    REG(s, MCI_VERSION) = MCI_VERSION_5_1;
    qcom_sdhci_update_pwr(s);
}

static void qcom_sdhci_realize(DeviceState *dev, Error **errp)
{
    QcomSdhciState *s = QCOM_SDHCI(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);
    DeviceState *hc = DEVICE(&s->sdhci);

    qdev_prop_set_uint64(hc, "capareg", CAPABILITIES);
    qdev_prop_set_uint8(hc, "sd-spec-version", 3);
    qdev_prop_set_uint8(hc, "uhs", UHS_I);
    if (!sysbus_realize(SYS_BUS_DEVICE(hc), errp)) {
        return;
    }
    object_property_set_link(OBJECT(&s->cqhci), "sdhci", OBJECT(&s->sdhci),
                             &error_abort);
    /* The inline crypto engine is at a fixed offset */
    qdev_prop_set_uint8(DEVICE(&s->cqhci), "crypto-cfg-ptr", 0x70);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->cqhci), errp)) {
        return;
    }
    memory_region_add_subregion(&s->cqe_container, 0, &s->cqhci.iomem);
    sysbus_connect_irq(SYS_BUS_DEVICE(hc), 0,
                       qemu_allocate_irq(qcom_sdhci_hc_irq, s, 0));
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->cqhci), 0,
                       qemu_allocate_irq(qcom_sdhci_cqe_irq, s, 0));
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->pwr_irq);
}

static void qcom_sdhci_init(Object *obj)
{
    QcomSdhciState *s = QCOM_SDHCI(obj);

    object_initialize_child(obj, "sdhci", &s->sdhci, TYPE_SYSBUS_SDHCI);
    object_property_add_alias(obj, "sd-bus", OBJECT(&s->sdhci), "sd-bus");
    object_property_add_alias(obj, "dma", OBJECT(&s->sdhci), "dma");

    object_initialize_child(obj, "cqhci", &s->cqhci, TYPE_CQHCI);
    object_property_add_alias(obj, "crypto", OBJECT(&s->cqhci), "crypto");

    memory_region_init(&s->container, obj, TYPE_QCOM_SDHCI, QCOM_SDHCI_SIZE);
    memory_region_init_io(&s->hc, obj, &qcom_sdhci_hc_ops, s,
                          "qcom-sdhci.hc", HC_SIZE);
    memory_region_init_io(&s->vendor, obj, &qcom_sdhci_vendor_ops, s,
                          "qcom-sdhci.vendor", QCOM_SDHCI_VENDOR_SIZE);
    memory_region_add_subregion(&s->container, 0, &s->hc);
    memory_region_add_subregion(&s->container, QCOM_SDHCI_VENDOR, &s->vendor);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->container);

    memory_region_init(&s->cqe_container, obj, "qcom-sdhci.cqe",
                       QCOM_SDHCI_SIZE);
    memory_region_init_io(&s->cqe_vendor, obj, &qcom_sdhci_cqe_vendor_ops, s,
                          "qcom-sdhci.cqe-vendor", QCOM_SDHCI_CQE_VENDOR_SIZE);
    memory_region_add_subregion(&s->cqe_container, QCOM_SDHCI_CQE_VENDOR,
                                &s->cqe_vendor);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->cqe_container);
}

static const VMStateDescription vmstate_qcom_sdhci = {
    .name = TYPE_QCOM_SDHCI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomSdhciState, QCOM_SDHCI_VENDOR_SIZE / 4),
        VMSTATE_UINT32_ARRAY(cqe_regs, QcomSdhciState,
                             QCOM_SDHCI_CQE_VENDOR_SIZE / 4),
        VMSTATE_BOOL(hc_level, QcomSdhciState),
        VMSTATE_BOOL(cqe_level, QcomSdhciState),
        VMSTATE_END_OF_LIST()
    },
};

static void qcom_sdhci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm SD host controller";
    dc->realize = qcom_sdhci_realize;
    dc->vmsd = &vmstate_qcom_sdhci;
    device_class_set_legacy_reset(dc, qcom_sdhci_reset);
}

static const TypeInfo qcom_sdhci_types[] = {
    {
        .name = TYPE_QCOM_SDHCI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomSdhciState),
        .instance_init = qcom_sdhci_init,
        .class_init = qcom_sdhci_class_init,
    },
};
DEFINE_TYPES(qcom_sdhci_types)
