/*
 * DWC3 USB controller as integrated in Qualcomm SoCs
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_USB_QCOM_DWC3_H
#define HW_USB_QCOM_DWC3_H

#include "hw/core/sysbus.h"
#include "hw/usb/gadget-host.h"
#include "hw/usb/hcd-dwc3.h"
#include "qom/object.h"

#define TYPE_QCOM_DWC3 "qcom-dwc3"
OBJECT_DECLARE_SIMPLE_TYPE(QcomDwc3State, QCOM_DWC3)

#define QCOM_DWC3_SIZE          0x100000
#define QCOM_DWC3_DEV_SIZE      0x500
#define QCOM_DWC3_GLUE_SIZE     0x400
/* Physical endpoints in device mode, as GHWPARAMS3 of the generic model says */
#define QCOM_DWC3_EPS           12

/* An endpoint in device mode: even numbers are OUT, odd ones IN */
typedef struct QcomDwc3Ep {
    /* A transfer is started; the controller works on the TRB at trb */
    bool active;
    bool stalled;
    uint64_t trb;
    /* Bytes of that TRB already transferred */
    uint32_t done;
    /* From the endpoint's configuration */
    uint32_t events;
    uint16_t packet;

    /* The host's transfer, which waits for TRBs */
    GadgetDone *host_done;
    const uint8_t *host_data;
    size_t host_len;
    size_t host_pos;
    bool host_zlp;
} QcomDwc3Ep;

/*
 * QEMU interface:
 *  + QOM property "dma": the memory that the controller sees
 *  + QOM link "host": the host at the other end of the cable in device mode
 *  + sysbus MMIO region 0: registers
 *  + sysbus IRQ 0: the controller
 *  + sysbus IRQ 1: power events
 */
struct QcomDwc3State {
    SysBusDevice parent_obj;

    MemoryRegion container;
    MemoryRegion dev_iomem;
    MemoryRegion evt_iomem;
    MemoryRegion glue_iomem;
    USBDWC3 dwc3;
    GadgetHost *host;
    qemu_irq irq;
    qemu_irq pwr_irq;
    bool xhci_level;

    uint32_t dev_regs[QCOM_DWC3_DEV_SIZE / 4];
    uint32_t glue_regs[QCOM_DWC3_GLUE_SIZE / 4];
    uint32_t pwr_level;

    /* The first event buffer, which is the only one used */
    uint32_t evt_adr[2];
    uint32_t evt_size;
    uint32_t evt_pos;
    uint32_t evt_count;

    /* A host reset the bus, and has not gone */
    bool link;
    QcomDwc3Ep ep[QCOM_DWC3_EPS];

    /* The control transfer of the host */
    uint32_t ctrl_phase;
    bool ctrl_not_ready;
    uint8_t setup[8];
    uint32_t ctrl_len;
    uint8_t ctrl_buf[4096];
    GadgetDone *ctrl_done;
};

#endif
