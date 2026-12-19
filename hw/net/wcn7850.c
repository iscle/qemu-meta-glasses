/*
 * Qualcomm WCN7850 wireless chip ("Hamilton", "kiwi"): Wi-Fi
 *
 * The chip has processors of its own. Their firmware is not executed; this
 * models the interfaces which it and the hardware offer to the host.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "wcn7850_internal.h"
#include "trace.h"

#define BAR_SIZE                (2 * MiB)

/* Selects which 512 KiB of the chip's address space are in the window */
#define REMAP_BAR_CTRL          0x310c
#define WINDOW_START            0x80000
#define WINDOW_SIZE             0x80000

static uint32_t chip_address(WcnState *s, hwaddr offset)
{
    if (offset < WINDOW_START) {
        return offset;
    }
    return extract32(s->window, 0, 6) * WINDOW_SIZE + (offset - WINDOW_START);
}

static uint64_t regs_read(void *opaque, hwaddr offset, unsigned size)
{
    WcnState *s = opaque;
    uint32_t addr = chip_address(s, offset);
    uint32_t value;

    if (offset == REMAP_BAR_CTRL) {
        return s->window;
    }
    trace_wcn7850_read(addr);
    if (wcn7850_reg_read(s, addr, &value)) {
        return value;
    }
    qemu_log_mask(LOG_UNIMP, "wcn7850: read of 0x%08x\n", addr);
    return 0;
}

static void regs_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    WcnState *s = opaque;
    uint32_t addr = chip_address(s, offset);

    if (offset == REMAP_BAR_CTRL) {
        s->window = value;
        return;
    }
    trace_wcn7850_write(addr, value);
    if (wcn7850_reg_write(s, addr, value)) {
        return;
    }
    qemu_log_mask(LOG_UNIMP, "wcn7850: write of 0x%" PRIx64 " to 0x%08x\n",
                  value, addr);
}

static const MemoryRegionOps regs_ops = {
    .read = regs_read,
    .write = regs_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/*
 * There is no flow control: what arrives without a connection or a free buffer
 * is lost, as on the air.
 */
static ssize_t wcn7850_net_receive(NetClientState *nc, const uint8_t *buf,
                                   size_t size)
{
    wcn7850_dp_receive(qemu_get_nic_opaque(nc), buf, size);
    return size;
}

static NetClientInfo net_info = {
    .type = NET_CLIENT_DRIVER_NIC,
    .size = sizeof(NICState),
    .receive = wcn7850_net_receive,
};

void wcn7850_set_mode(WcnState *s, unsigned mode)
{
    trace_wcn7850_mode(mode);
    s->mode = mode;
    wcn7850_wmi_reset(s);
    wcn7850_dp_reset(s);
    wcn7850_ce_reset(s);
    if (mode != WCN7850_MODE_OFF) {
        /* waits until the host provides a buffer */
        wcn7850_htc_start(s);
    }
}

static void power_on_reset(WcnState *s)
{
    s->window = 0;
    s->mode = WCN7850_MODE_OFF;
    wcn7850_wmi_reset(s);
    wcn7850_dp_reset(s);
    wcn7850_ce_reset(s);
    wcn7850_mhi_reset(s);
    wcn7850_wlfw_reset(s);
    memcpy(s->mac, s->conf.macaddr.a, sizeof(s->mac));
}

/*
 * PERST#. The host also asserts it to turn the link off while it sleeps. In
 * M3, the chip has only lost its connection then, and the firmware goes on.
 */
static void wcn7850_reset(DeviceState *dev)
{
    WcnState *s = WCN7850(dev);

    if (!s->enabled || !wcn7850_mhi_in_m3(s)) {
        power_on_reset(s);
    }
}

static void wcn7850_enable(void *opaque, int n, int level)
{
    WcnState *s = opaque;

    if (s->enabled && !level) {
        power_on_reset(s);
    }
    s->enabled = level;
}

static void wcn7850_realize(PCIDevice *dev, Error **errp)
{
    WcnState *s = WCN7850(dev);

    if (!s->ssid || strlen(s->ssid) > 32) {
        error_setg(errp, "the network needs a name of at most 32 characters");
        return;
    }
    qemu_macaddr_default_if_unset(&s->conf.macaddr);
    if (pci_pm_init(dev, 0x40, errp) < 0 ||
        msi_init(dev, 0x50, WCN7850_VECTORS, true, true, errp) < 0 ||
        pcie_endpoint_cap_init(dev, 0x70) < 0) {
        return;
    }
    pci_set_word(dev->wmask + dev->pm_cap + PCI_PM_CTRL,
                 PCI_PM_CTRL_STATE_MASK | PCI_PM_CTRL_PME_ENABLE);
    pci_set_word(dev->config + dev->pm_cap + PCI_PM_PMC,
                 3 | PCI_PM_CAP_PME_D0 | PCI_PM_CAP_PME_D3hot |
                 PCI_PM_CAP_PME_D3cold);
    /* Generation 3 with 2 lanes */
    pci_set_long(dev->config + 0x70 + PCI_EXP_LNKCAP,
                 PCI_EXP_LNKCAP_SLS_8_0GB | (2 << 4));

    memory_region_init(&s->bar, OBJECT(s), "wcn7850", BAR_SIZE);
    memory_region_init_io(&s->regs_mr, OBJECT(s), &regs_ops, s, "wcn7850-regs",
                          BAR_SIZE);
    memory_region_add_subregion_overlap(&s->bar, 0, &s->regs_mr, -1);
    qdev_init_gpio_in_named(DEVICE(dev), wcn7850_enable, "enable", 1);
    wcn7850_mhi_init(s);
    wcn7850_ce_init(s);
    wcn7850_wmi_init(s);
    fifo8_create(&s->ipcr_queue, IPCR_QUEUE_SIZE);
    memory_region_add_subregion(&s->bar, 0, &s->mhi_mr);
    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_SPACE_MEMORY |
                             PCI_BASE_ADDRESS_MEM_TYPE_64, &s->bar);

    s->nic = qemu_new_nic(&net_info, &s->conf, TYPE_WCN7850,
                          DEVICE(dev)->id, &DEVICE(dev)->mem_reentrancy_guard,
                          s);
    qemu_format_nic_info_str(qemu_get_queue(s->nic), s->conf.macaddr.a);
}

static void wcn7850_exit(PCIDevice *dev)
{
    WcnState *s = WCN7850(dev);

    qemu_del_nic(s->nic);
    timer_del(&s->boot_timer);
    timer_del(&s->scan.timer);
    fifo8_destroy(&s->ipcr_queue);
    wcn7850_ce_exit(s);
    pcie_cap_exit(dev);
    msi_uninit(dev);
}

static const VMStateDescription vmstate_mhi_channel = {
    .name = "wcn7850/mhi-channel",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(running, MhiChannel),
        VMSTATE_UINT32(event_ring, MhiChannel),
        VMSTATE_UINT64(base, MhiChannel),
        VMSTATE_UINT64(size, MhiChannel),
        VMSTATE_UINT64(rp, MhiChannel),
        VMSTATE_UINT64(wp, MhiChannel),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_service = {
    .name = "wcn7850/service",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(service, WcnService),
        VMSTATE_UINT32(ce, WcnService),
        VMSTATE_END_OF_LIST()
    }
};

static const VMStateDescription vmstate_vdev = {
    .name = "wcn7850/vdev",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(up, WcnVdev),
        VMSTATE_BOOL(associated, WcnVdev),
        VMSTATE_UINT8_ARRAY(mac, WcnVdev, ETH_ALEN),
        VMSTATE_UINT64(tx_packets, WcnVdev),
        VMSTATE_UINT64(tx_bytes, WcnVdev),
        VMSTATE_UINT64(rx_packets, WcnVdev),
        VMSTATE_UINT64(rx_bytes, WcnVdev),
        VMSTATE_END_OF_LIST()
    }
};

static int wcn7850_post_load(void *opaque, int version_id)
{
    WcnState *s = opaque;

    if (s->num_services > WCN7850_SERVICES ||
        s->scan.channels > WCN7850_SCAN_CHANNELS ||
        s->scan.channel > s->scan.channels) {
        return -EINVAL;
    }
    for (unsigned i = 0; i < WCN7850_ENDPOINTS; i++) {
        if (s->ep[i].ce >= WCN7850_CES) {
            return -EINVAL;
        }
    }
    qemu_bh_schedule(s->ring_bh);
    return 0;
}

static const VMStateDescription vmstate_wcn7850 = {
    .name = TYPE_WCN7850,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = wcn7850_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_PCI_DEVICE(parent_obj, WcnState),
        VMSTATE_UINT32(window, WcnState),
        VMSTATE_UINT32_ARRAY(mhi, WcnState, MHI_SIZE / 4),
        VMSTATE_UINT32(ee, WcnState),
        VMSTATE_BOOL(ee_event_pending, WcnState),
        VMSTATE_UINT64(cmd_rp, WcnState),
        VMSTATE_STRUCT_ARRAY(chan, WcnState, MHI_CHANNELS, 1,
                             vmstate_mhi_channel, MhiChannel),
        VMSTATE_TIMER(boot_timer, WcnState),
        VMSTATE_UINT8_ARRAY(fw_version, WcnState, 128),
        VMSTATE_FIFO8(ipcr_queue, WcnState),
        VMSTATE_UINT32(host_node, WcnState),
        VMSTATE_UINT32(wlfw_client, WcnState),
        VMSTATE_UINT32(mode, WcnState),
        VMSTATE_UINT8_ARRAY(mac, WcnState, ETH_ALEN),
        VMSTATE_UINT32_ARRAY(umac, WcnState, WCN7850_UMAC_SIZE / 4),
        VMSTATE_UINT32_ARRAY(ce, WcnState, WCN7850_CE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(shadow, WcnState, WCN7850_SHADOW_REGS),
        VMSTATE_UINT32_ARRAY(cmem, WcnState, WCN7850_CMEM_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(vdev, WcnState, WCN7850_VDEVS, 1, vmstate_vdev,
                             WcnVdev),
        VMSTATE_UINT32_ARRAY(dp_loop, WcnState, WCN7850_DP_LOOPS),
        VMSTATE_BOOL(enabled, WcnState),
        VMSTATE_BOOL(suspended, WcnState),
        VMSTATE_BOOL(force_wake, WcnState),
        VMSTATE_UINT64(rx.base, WcnState),
        VMSTATE_UINT64(rx.head_addr, WcnState),
        VMSTATE_UINT64(rx.tail_addr, WcnState),
        VMSTATE_UINT32(rx.size, WcnState),
        VMSTATE_UINT32(rx.entry, WcnState),
        VMSTATE_UINT32(rx.tail, WcnState),
        VMSTATE_UINT32(rx.buffer_size, WcnState),
        VMSTATE_UINT32(rx.packet_offset, WcnState),
        VMSTATE_UINT32(rx.msdu_end_offset, WcnState),
        VMSTATE_UINT32(rx.msdu_end_mask, WcnState),
        VMSTATE_UINT32(rx.mpdu_start_offset, WcnState),
        VMSTATE_UINT32(rx.mpdu_start_mask, WcnState),
        VMSTATE_UINT32(ce_out, WcnState),
        VMSTATE_UINT32_ARRAY(ce_loop, WcnState, WCN7850_CES),
        VMSTATE_STRUCT_ARRAY(ce_queue, WcnState, WCN7850_CES, 1, vmstate_fifo8,
                             Fifo8),
        VMSTATE_STRUCT_ARRAY(service, WcnState, WCN7850_SERVICES, 1,
                             vmstate_service, WcnService),
        VMSTATE_UINT32(num_services, WcnState),
        VMSTATE_STRUCT_ARRAY(ep, WcnState, WCN7850_ENDPOINTS, 1,
                             vmstate_service, WcnService),
        VMSTATE_UINT32(credits_used, WcnState),
        VMSTATE_TIMER(scan.timer, WcnState),
        VMSTATE_BOOL(scan.active, WcnState),
        VMSTATE_UINT32(scan.id, WcnState),
        VMSTATE_UINT32(scan.requestor, WcnState),
        VMSTATE_UINT32(scan.vdev, WcnState),
        VMSTATE_UINT32(scan.dwell, WcnState),
        VMSTATE_UINT32(scan.channel, WcnState),
        VMSTATE_UINT32(scan.channels, WcnState),
        VMSTATE_UINT16_ARRAY(scan.freq, WcnState, WCN7850_SCAN_CHANNELS),
        VMSTATE_UINT16(ap_sequence, WcnState),
        VMSTATE_END_OF_LIST()
    }
};

static const Property wcn7850_properties[] = {
    DEFINE_NIC_PROPERTIES(WcnState, conf),
    DEFINE_PROP_STRING("ssid", WcnState, ssid),
};

static void wcn7850_init(Object *obj)
{
    WCN7850(obj)->ssid = g_strdup("QEMU");
}

static void wcn7850_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    k->vendor_id = 0x17cb;
    k->device_id = 0x1107;
    k->revision = 1;
    k->class_id = PCI_CLASS_NETWORK_OTHER;
    k->realize = wcn7850_realize;
    k->exit = wcn7850_exit;
    device_class_set_legacy_reset(dc, wcn7850_reset);
    dc->vmsd = &vmstate_wcn7850;
    device_class_set_props(dc, wcn7850_properties);
    dc->desc = "Qualcomm WCN7850 wireless chip";
    set_bit(DEVICE_CATEGORY_NETWORK, dc->categories);
}

static const TypeInfo wcn7850_types[] = {
    {
        .name = TYPE_WCN7850,
        .parent = TYPE_PCI_DEVICE,
        .instance_size = sizeof(WcnState),
        .instance_init = wcn7850_init,
        .class_init = wcn7850_class_init,
        .interfaces = (const InterfaceInfo[]) {
            { INTERFACE_PCIE_DEVICE },
            { }
        },
    },
};
DEFINE_TYPES(wcn7850_types)
