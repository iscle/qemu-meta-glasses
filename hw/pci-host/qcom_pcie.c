/*
 * Qualcomm PCI Express root complex
 *
 * This is a DesignWare controller with a wrapper from Qualcomm (PARF) around
 * it, for one device. The device behind it comes and goes with its power supply
 * and reset signal, which are GPIOs.
 *
 * Accesses to the configuration space of the device go through a window, which
 * the address translation (iATU) turns into such requests. Memory accesses in
 * both directions are not translated: software leaves the iATU alone for them.
 *
 * The wrapper has a table which maps the requester ID to the stream ID for the
 * SMMU. It is not used; the board connects the stream of the only device. There
 * are no power states of the link, no errors, and no hot-plug events. Registers
 * without a function keep what is written to them.
 *
 * The register layout is from Linux (pcie-qcom.c, pcie-designware.h), and from
 * the vendor's driver.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/pci-host/qcom_pcie.h"
#include "hw/pci/msi.h"
#include "hw/pci/pci_bus.h"
#include "hw/pci/pci_host.h"
#include "hw/pci/pcie_port.h"
#include "migration/vmstate.h"
#include "trace.h"

/* Wrapper */
#define PARF_LTSSM              0x1b0
#define   PARF_LTSSM_EN         BIT(8)
#define   LTSSM_DETECT          0x00    /* state, in the lowest bits */
#define   LTSSM_L0              0x11
#define PARF_INT_ALL_STATUS     0x224
#define PARF_INT_ALL_CLEAR      0x228
#define PARF_INT_ALL_MASK       0x22c
#define   PARF_INT_LINK_DOWN    BIT(1)

/* Areas of the controller */
#define CORE_ELBI               0xf20
#define CORE_IATU               0x1000
#define CORE_END                0x2000

#define ELBI_SYS_STTS           0x08
#define   SYS_STTS_LINK_UP      BIT(10)
#define   SYS_STTS_LTSSM_L0     (0x11 << 12)

/* Outbound regions of the iATU; the inbound ones are in between */
#define IATU_REGIONS            8
#define IATU(n, reg)            (((n) * 0x200 + (reg)) / 4)
#define IATU_CTRL1              0x00
#define   IATU_TYPE(x)          extract32(x, 0, 5)
#define   IATU_TYPE_CFG0        4
#define   IATU_TYPE_CFG1        5
#define IATU_CTRL2              0x04
#define   IATU_ENABLE           BIT(31)
#define IATU_LOWER_BASE         0x08
#define IATU_UPPER_BASE         0x0c
#define IATU_LIMIT              0x10
#define IATU_LOWER_TARGET       0x14

/* Configuration space of the root port */
#define ROOT_MSI_OFFSET         0x50
#define ROOT_EXP_OFFSET         0x70
#define ROOT_PORT_LOGIC         0x700
#define ROOT_MISC_CONTROL       0x8bc
#define   MISC_CONTROL_RO_WR_EN BIT(0)

static void qcom_pcie_update_irq(QcomPcieState *s)
{
    qemu_set_irq(s->irq, s->parf_regs[PARF_INT_ALL_STATUS / 4] &
                         s->parf_regs[PARF_INT_ALL_MASK / 4]);
}

static void qcom_pcie_update_link(QcomPcieState *s)
{
    PCIDevice *root = PCI_DEVICE(&s->root);
    PCIBus *bus = pci_bridge_get_sec_bus(PCI_BRIDGE(&s->root));
    bool up = s->perst_n && s->powered && bus->devices[0] &&
              s->parf_regs[PARF_LTSSM / 4] & PARF_LTSSM_EN;
    uint8_t *status = root->config + ROOT_EXP_OFFSET + PCI_EXP_LNKSTA;
    unsigned speed = 0, width = 0;

    if (up == s->link_up) {
        return;
    }
    trace_qcom_pcie_link(up);
    s->link_up = up;
    if (up) {
        const uint8_t *cap = bus->devices[0]->config +
                             bus->devices[0]->exp.exp_cap + PCI_EXP_LNKCAP;
        const uint8_t *own = root->config + ROOT_EXP_OFFSET;

        speed = MIN(pci_get_long(cap) & PCI_EXP_LNKCAP_SLS,
                    pci_get_word(own + PCI_EXP_LNKCTL2) & PCI_EXP_LNKCTL2_TLS);
        width = MIN(pci_get_long(cap) & PCI_EXP_LNKCAP_MLW,
                    pci_get_long(own + PCI_EXP_LNKCAP) & PCI_EXP_LNKCAP_MLW);
        pci_set_word(status, MAX(speed, 1) | width | PCI_EXP_LNKSTA_DLLLA);
    } else {
        pci_set_word(status, 0);
        s->parf_regs[PARF_INT_ALL_STATUS / 4] |= PARF_INT_LINK_DOWN;
        qcom_pcie_update_irq(s);
    }
}

/* The device is in reset when it has no power, too */
static void qcom_pcie_set_gpio(void *opaque, int n, int level)
{
    QcomPcieState *s = opaque;
    bool *state = n ? &s->powered : &s->perst_n;

    if (*state == !!level) {
        return;
    }
    *state = level;
    if (!level) {
        bus_cold_reset(BUS(pci_bridge_get_sec_bus(PCI_BRIDGE(&s->root))));
    }
    qcom_pcie_update_link(s);
}

static uint64_t parf_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPcieState *s = opaque;
    uint32_t value = s->parf_regs[offset / 4];

    if (offset == PARF_LTSSM) {
        value = deposit32(value, 0, 6, s->link_up ? LTSSM_L0 : LTSSM_DETECT);
    }
    return value;
}

static void parf_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomPcieState *s = opaque;

    trace_qcom_pcie_parf_write(offset, value);
    switch (offset) {
    case PARF_INT_ALL_STATUS:
        return;
    case PARF_INT_ALL_CLEAR:
        s->parf_regs[PARF_INT_ALL_STATUS / 4] &= ~value;
        qcom_pcie_update_irq(s);
        return;
    }
    s->parf_regs[offset / 4] = value;
    if (offset == PARF_INT_ALL_MASK) {
        qcom_pcie_update_irq(s);
    } else if (offset == PARF_LTSSM) {
        qcom_pcie_update_link(s);
    }
}

static const MemoryRegionOps parf_ops = {
    .read = parf_read,
    .write = parf_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* The status registers read as zero, which means ready */
static uint64_t phy_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPcieState *s = opaque;

    return s->phy_regs[offset / 4];
}

static void phy_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomPcieState *s = opaque;

    s->phy_regs[offset / 4] = value;
}

static const MemoryRegionOps phy_ops = {
    .read = phy_read,
    .write = phy_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t core_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomPcieState *s = opaque;

    if (offset < CORE_ELBI) {
        return pci_host_config_read_common(PCI_DEVICE(&s->root), offset,
                                           PCIE_CONFIG_SPACE_SIZE, size);
    }
    if (size != 4) {
        return 0;
    }
    if (offset == CORE_ELBI + ELBI_SYS_STTS) {
        return s->link_up ? SYS_STTS_LINK_UP | SYS_STTS_LTSSM_L0 : 0;
    }
    return offset < CORE_IATU ? s->elbi_regs[(offset - CORE_ELBI) / 4] :
                                s->iatu_regs[(offset - CORE_IATU) / 4];
}

static void core_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomPcieState *s = opaque;
    PCIDevice *root = PCI_DEVICE(&s->root);

    trace_qcom_pcie_core_write(offset, value);
    if (offset < CORE_ELBI) {
        if (offset == PCI_VENDOR_ID && size == 4 &&
            pci_get_long(root->config + ROOT_MISC_CONTROL) &
            MISC_CONTROL_RO_WR_EN) {
            pci_set_long(root->config, value);
            return;
        }
        pci_host_config_write_common(root, offset, PCIE_CONFIG_SPACE_SIZE,
                                     value, size);
    } else if (size == 4) {
        if (offset < CORE_IATU) {
            s->elbi_regs[(offset - CORE_ELBI) / 4] = value;
        } else {
            s->iatu_regs[(offset - CORE_IATU) / 4] = value;
        }
    }
}

static const MemoryRegionOps core_ops = {
    .read = core_read,
    .write = core_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

static PCIDevice *config_device(QcomPcieState *s, hwaddr *offset)
{
    uint64_t addr = s->config_base + *offset;

    if (!s->link_up) {
        return NULL;
    }
    for (int i = 0; i < IATU_REGIONS; i++) {
        const uint32_t *r = &s->iatu_regs[IATU(i, 0)];
        uint64_t base = deposit64(r[IATU_LOWER_BASE / 4], 32, 32,
                                  r[IATU_UPPER_BASE / 4]);
        uint64_t limit = deposit64(base, 0, 32, r[IATU_LIMIT / 4]);
        unsigned type = IATU_TYPE(r[IATU_CTRL1 / 4]);
        uint64_t target = r[IATU_LOWER_TARGET / 4] + (addr - base);

        if (!(r[IATU_CTRL2 / 4] & IATU_ENABLE) || addr < base || addr > limit ||
            (type != IATU_TYPE_CFG0 && type != IATU_TYPE_CFG1)) {
            continue;
        }
        *offset = extract64(target, 0, 12);
        if (type == IATU_TYPE_CFG0) {
            /* For the device on the link, whichever number that bus has */
            return pci_bridge_get_sec_bus(PCI_BRIDGE(&s->root))->devices[
                extract64(target, 16, 8)];
        }
        return pci_find_device(PCI_HOST_BRIDGE(s)->bus,
                               extract64(target, 24, 8),
                               extract64(target, 16, 8));
    }
    return NULL;
}

static uint64_t config_read(void *opaque, hwaddr offset, unsigned size)
{
    PCIDevice *dev = config_device(opaque, &offset);

    return dev ? pci_host_config_read_common(dev, offset, pci_config_size(dev),
                                             size) : UINT64_MAX;
}

static void config_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    PCIDevice *dev = config_device(opaque, &offset);

    if (dev) {
        pci_host_config_write_common(dev, offset, pci_config_size(dev), value,
                                     size);
    }
}

static const MemoryRegionOps config_ops = {
    .read = config_read,
    .write = config_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Nobody answers in the memory space, and all bits are set */
static uint64_t no_device_read(void *opaque, hwaddr offset, unsigned size)
{
    return UINT64_MAX;
}

static void no_device_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size)
{
}

static const MemoryRegionOps no_device_ops = {
    .read = no_device_read,
    .write = no_device_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static void qcom_pcie_set_intx(void *opaque, int n, int level)
{
    QcomPcieState *s = opaque;

    qemu_set_irq(s->intx[n], level);
}

static AddressSpace *qcom_pcie_get_as(PCIBus *bus, void *opaque, int devfn)
{
    QcomPcieState *s = opaque;

    return &s->dma_as;
}

static const PCIIOMMUOps qcom_pcie_iommu_ops = {
    .get_address_space = qcom_pcie_get_as,
};

static const char *qcom_pcie_root_bus_path(PCIHostState *host, PCIBus *bus)
{
    return "0000:00";
}

static void qcom_pcie_reset_hold(Object *obj, ResetType type)
{
    QcomPcieState *s = QCOM_PCIE(obj);

    s->link_up = false;
    memset(s->parf_regs, 0, sizeof(s->parf_regs));
    memset(s->phy_regs, 0, sizeof(s->phy_regs));
    memset(s->elbi_regs, 0, sizeof(s->elbi_regs));
    memset(s->iatu_regs, 0, sizeof(s->iatu_regs));
    qcom_pcie_update_irq(s);
}

static void qcom_pcie_init(Object *obj)
{
    QcomPcieState *s = QCOM_PCIE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->parf, obj, &parf_ops, s, "qcom-pcie-parf",
                          sizeof(s->parf_regs));
    memory_region_init_io(&s->phy, obj, &phy_ops, s, "qcom-pcie-phy",
                          sizeof(s->phy_regs));
    memory_region_init_io(&s->core, obj, &core_ops, s, "qcom-pcie-core",
                          CORE_END);
    memory_region_init_io(&s->config, obj, &config_ops, s, "qcom-pcie-config",
                          0x100000);
    memory_region_init(&s->mem, obj, "qcom-pcie-mem", UINT64_MAX);
    memory_region_init_io(&s->no_device, obj, &no_device_ops, s,
                          "qcom-pcie-no-device", UINT64_MAX);
    memory_region_add_subregion_overlap(&s->mem, 0, &s->no_device, -1);
    memory_region_init(&s->io, obj, "qcom-pcie-io", 64 * 1024);
    sysbus_init_mmio(sbd, &s->parf);
    sysbus_init_mmio(sbd, &s->phy);
    sysbus_init_mmio(sbd, &s->core);
    sysbus_init_mmio(sbd, &s->config);
    sysbus_init_mmio(sbd, &s->mem);
    sysbus_init_irq(sbd, &s->irq);
    for (int i = 0; i < PCI_NUM_PINS; i++) {
        sysbus_init_irq(sbd, &s->intx[i]);
    }
    qdev_init_gpio_in(DEVICE(obj), qcom_pcie_set_gpio, 2);

    object_initialize_child(obj, "root", &s->root, TYPE_QCOM_PCIE_ROOT);
    qdev_prop_set_int32(DEVICE(&s->root), "addr", PCI_DEVFN(0, 0));
    qdev_prop_set_bit(DEVICE(&s->root), "multifunction", false);
}

static void qcom_pcie_realize(DeviceState *dev, Error **errp)
{
    PCIHostState *host = PCI_HOST_BRIDGE(dev);
    QcomPcieState *s = QCOM_PCIE(dev);

    if (!s->dma_mr) {
        error_setg(errp, "dma property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, TYPE_QCOM_PCIE);
    host->bus = pci_register_root_bus(dev, "pcie", qcom_pcie_set_intx,
                                      pci_swizzle_map_irq_fn, s, &s->mem,
                                      &s->io, 0, PCI_NUM_PINS, TYPE_PCIE_BUS);
    host->bus->flags |= PCI_BUS_EXTENDED_CONFIG_SPACE;
    pci_setup_iommu(host->bus, &qcom_pcie_iommu_ops, s);
    qdev_realize(DEVICE(&s->root), BUS(host->bus), errp);
}

static const VMStateDescription vmstate_qcom_pcie = {
    .name = TYPE_QCOM_PCIE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(perst_n, QcomPcieState),
        VMSTATE_BOOL(powered, QcomPcieState),
        VMSTATE_BOOL(link_up, QcomPcieState),
        VMSTATE_UINT32_ARRAY(parf_regs, QcomPcieState, 0x3000 / 4),
        VMSTATE_UINT32_ARRAY(phy_regs, QcomPcieState, 0x2000 / 4),
        VMSTATE_UINT32_ARRAY(elbi_regs, QcomPcieState, 0xe0 / 4),
        VMSTATE_UINT32_ARRAY(iatu_regs, QcomPcieState, 0x1000 / 4),
        VMSTATE_END_OF_LIST()
    }
};

static const Property qcom_pcie_properties[] = {
    DEFINE_PROP_LINK("dma", QcomPcieState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("config-base", QcomPcieState, config_base, 0),
};

static void qcom_pcie_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    PCIHostBridgeClass *hc = PCI_HOST_BRIDGE_CLASS(klass);

    hc->root_bus_path = qcom_pcie_root_bus_path;
    rc->phases.hold = qcom_pcie_reset_hold;
    dc->realize = qcom_pcie_realize;
    dc->vmsd = &vmstate_qcom_pcie;
    dc->desc = "Qualcomm PCI Express root complex";
    dc->fw_name = "pci";
    device_class_set_props(dc, qcom_pcie_properties);
}

/* The root port */

static void qcom_pcie_root_write(PCIDevice *dev, uint32_t address,
                                 uint32_t value, int len)
{
    pci_bridge_write_config(dev, address, value, len);
    msi_write_config(dev, address, value, len);
}

static void qcom_pcie_root_reset(DeviceState *dev)
{
    PCIDevice *d = PCI_DEVICE(dev);

    pci_bridge_reset(dev);
    pci_set_word(d->config + ROOT_EXP_OFFSET + PCI_EXP_LNKSTA, 0);
    memset(d->config + ROOT_PORT_LOGIC, 0,
           PCIE_CONFIG_SPACE_SIZE - ROOT_PORT_LOGIC);
}

static void qcom_pcie_root_realize(PCIDevice *dev, Error **errp)
{
    uint8_t *cap;

    PCI_BRIDGE(dev)->bus_name = "pcie.1";
    pci_config_set_interrupt_pin(dev->config, 1);
    pci_bridge_initfn(dev, TYPE_PCIE_BUS);
    pcie_port_init_reg(dev);
    /* Devices write MSIs to memory, where the interrupt controller is */
    msi_nonbroken = true;
    if (msi_init(dev, ROOT_MSI_OFFSET, 32, true, true, errp) < 0 ||
        pcie_cap_init(dev, ROOT_EXP_OFFSET, PCI_EXP_TYPE_ROOT_PORT, 0,
                      errp) < 0) {
        return;
    }
    /* Generation 3 with 2 lanes, and it can tell that the link is active */
    cap = dev->config + ROOT_EXP_OFFSET;
    pci_set_long(cap + PCI_EXP_LNKCAP,
                 PCI_EXP_LNKCAP_SLS_8_0GB | (2 << 4) | PCI_EXP_LNKCAP_DLLLARC);
    pci_set_long(cap + PCI_EXP_LNKCAP2, PCI_EXP_LNKCAP2_SLS_2_5GB |
                 PCI_EXP_LNKCAP2_SLS_5_0GB | PCI_EXP_LNKCAP2_SLS_8_0GB);
    pci_set_word(cap + PCI_EXP_LNKCTL2, 3);
    pci_set_word(dev->wmask + ROOT_EXP_OFFSET + PCI_EXP_LNKCTL2,
                 PCI_EXP_LNKCTL2_TLS);
    /* Registers of the controller */
    memset(dev->wmask + ROOT_PORT_LOGIC, 0xff,
           PCIE_CONFIG_SPACE_SIZE - ROOT_PORT_LOGIC);
}

static void qcom_pcie_root_exit(PCIDevice *dev)
{
    pcie_cap_exit(dev);
    msi_uninit(dev);
    pci_bridge_exitfn(dev);
}

static const VMStateDescription vmstate_qcom_pcie_root = {
    .name = TYPE_QCOM_PCIE_ROOT,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj.parent_obj, QcomPcieRoot),
        VMSTATE_END_OF_LIST()
    }
};

static void qcom_pcie_root_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->vendor_id = 0x17cb;
    k->device_id = 0x0113;
    k->class_id = PCI_CLASS_BRIDGE_PCI;
    k->realize = qcom_pcie_root_realize;
    k->exit = qcom_pcie_root_exit;
    k->config_read = pci_default_read_config;
    k->config_write = qcom_pcie_root_write;
    device_class_set_legacy_reset(dc, qcom_pcie_root_reset);
    dc->vmsd = &vmstate_qcom_pcie_root;
    /* Only as a part of the root complex */
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
}

static const TypeInfo qcom_pcie_types[] = {
    {
        .name = TYPE_QCOM_PCIE,
        .parent = TYPE_PCI_HOST_BRIDGE,
        .instance_size = sizeof(QcomPcieState),
        .instance_init = qcom_pcie_init,
        .class_init = qcom_pcie_class_init,
    }, {
        .name = TYPE_QCOM_PCIE_ROOT,
        .parent = TYPE_PCI_BRIDGE,
        .instance_size = sizeof(QcomPcieRoot),
        .class_init = qcom_pcie_root_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { }
        },
    },
};
DEFINE_TYPES(qcom_pcie_types)
