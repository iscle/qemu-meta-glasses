/*
 * DWC3 USB controller as integrated in Qualcomm SoCs
 *
 * This adds two things to the generic model, which is for host mode: the
 * device mode, and the registers of the glue logic (QSCRATCH).
 *
 * In device mode the controller talks to the host of a cable (gadget-host.c),
 * which may be plugged in. Software gives the controller transfers as rings of
 * transfer request blocks (TRBs) in memory, one ring per physical endpoint,
 * and learns about the bus and the transfers from events, which the
 * controller writes to an event buffer in memory. As Linux and the databook's
 * register descriptions use them:
 *
 *  - The bus: when the host resets the bus, a reset event and a "connection
 *    done" event with the speed, always high speed here. When the cable goes,
 *    a disconnection event.
 *  - Endpoint commands start a transfer at a TRB, update it once software
 *    gave more TRBs to the controller, and end it.
 *  - A TRB belongs to the controller while its HWO bit is set. When the
 *    controller is done with it, it clears HWO and writes back how many bytes
 *    of the buffer it did not use. A TRB with IOC then gives an event, which
 *    says "transfer complete" if the TRB is the last one (LST), or else "in
 *    progress". A short packet ends a chain of TRBs (CHN); those left keep
 *    their HWO bit.
 *  - Control transfers are three stages on the physical endpoints 0 and 1:
 *    the setup packet goes to a SETUP TRB on endpoint 0. Then, for the data
 *    and status stages, the controller says that it is not ready for the
 *    direction the host asks for, until software starts a transfer there.
 *
 * Isochronous endpoints and streams are not modelled.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/usb/qcom_dwc3.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "trace.h"

/* Both modes: value of the field in GHWPARAMS0 */
#define MODE_DRD                2

/* Global registers, from the base of those in the generic model */
#define GUSB2PHYCFG             (0x100 / 4)
#define GHWPARAMS7              (0x5c / 4)
/*
 * Assumed: the size of the RAM for the FIFOs, in units of the bus width,
 * which software divides up between the IN endpoints
 */
#define RAM1_DEPTH              0x1000
#define   GUSB2PHYCFG_SUSPHY    BIT(6)

/* The first event buffer */
#define EVT_BASE                0xc400
#define GEVNTADRLO              0x0
#define GEVNTADRHI              0x4
#define GEVNTSIZ                0x8
#define   GEVNTSIZ_INTMASK      BIT(31)
#define GEVNTCOUNT              0xc

/* Device mode registers */
#define DEV_BASE                0xc700
#define DCFG                    0x000
#define DCTL                    0x004
#define   DCTL_RUN_STOP         BIT(31)
#define   DCTL_CSFTRST          BIT(30)
#define DEVTEN                  0x008
#define DSTS                    0x00c
#define   DSTS_DEVCTRLHLT       BIT(22)
#define   DSTS_LINK_U0          (0 << 18)
#define   DSTS_LINK_SS_DIS      (4 << 18)
#define   DSTS_LINK_RX_DET      (5 << 18)
#define   DSTS_RXFIFOEMPTY      BIT(17)
#define   DSTS_HIGHSPEED        0
#define DGCMD                   0x014
#define DEP_BASE                0x100   /* one every 16 bytes */
#define DEPCMDPAR1              0x4
#define DEPCMDPAR0              0x8
#define DEPCMD                  0xc
#define   CMD_TYPE_MASK         0xf
#define   CMD_IOC               BIT(8)
#define   CMD_ACT               BIT(10)
#define   CMD_STATUS_MASK       (0xf << 12)
#define   CMD_PARAM_SHIFT       16
#define DEPCMD_LAST             0x2fc

/* Endpoint commands */
#define EP_SETEPCONFIG          1
#define EP_SETSTALL             4
#define EP_CLEARSTALL           5
#define EP_STARTTRANSFER        6
#define EP_UPDATETRANSFER       7
#define EP_ENDTRANSFER          8

/* Parameter 1 of the endpoint's configuration: which events it wants */
#define DEPCFG_XFER_COMPLETE    BIT(8)
#define DEPCFG_XFER_IN_PROGRESS BIT(9)
#define DEPCFG_XFER_NOT_READY   BIT(10)

/* Events */
#define DEVT_DISCONNECT         0
#define DEVT_RESET              1
#define DEVT_CONNECT_DONE       2
#define DEPEVT_XFERCOMPLETE     1
#define DEPEVT_XFERINPROGRESS   2
#define DEPEVT_XFERNOTREADY     3
#define DEPEVT_EPCMDCMPLT       7
#define STATUS_SHORT            BIT(1)
#define STATUS_IOC              BIT(2)
#define STATUS_LST              BIT(3)
#define STATUS_CONTROL_DATA     1
#define STATUS_CONTROL_STATUS   2

/* TRBs */
#define TRB_SIZE                16
#define TRB_SIZE_MASK           0xffffff
#define TRB_HWO                 BIT(0)
#define TRB_LST                 BIT(1)
#define TRB_CHN                 BIT(2)
#define TRB_ISP_IMI             BIT(10)
#define TRB_IOC                 BIT(11)
#define TRB_TYPE(ctrl)          extract32(ctrl, 4, 6)
#define TRBCTL_LINK             8

/* Glue logic */
#define GLUE_BASE               0xf8800
#define PWR_EVNT_IRQ_STAT       0x058
#define   PWR_EVNT_LPM_IN_L2    BIT(4)
#define PWR_EVNT_IRQ_MASK       0x05c

/* The control transfer */
enum {
    CTRL_IDLE,
    CTRL_SETUP,
    CTRL_DATA,
    CTRL_STATUS,
};

/* High speed */
#define EP0_PACKET              64
#define BULK_PACKET             512

typedef struct Trb {
    uint64_t addr;
    uint32_t bp[2];
    uint32_t size;
    uint32_t ctrl;
} Trb;

static AddressSpace *qcom_dwc3_as(QcomDwc3State *s)
{
    return s->dwc3.sysbus_xhci.xhci.as;
}

static void qcom_dwc3_update_irq(QcomDwc3State *s)
{
    bool dev = s->evt_count && !(s->evt_size & GEVNTSIZ_INTMASK);

    qemu_set_irq(s->irq, dev || s->xhci_level);
}

static void qcom_dwc3_xhci_irq(void *opaque, int n, int level)
{
    QcomDwc3State *s = opaque;

    s->xhci_level = level;
    qcom_dwc3_update_irq(s);
}

static void qcom_dwc3_update_pwr(QcomDwc3State *s)
{
    uint32_t level = 0;

    /* Without a host the PHY suspends when it is allowed to */
    if ((s->dwc3.regs[GUSB2PHYCFG] & GUSB2PHYCFG_SUSPHY) &&
        !(s->dev_regs[DCTL / 4] & DCTL_RUN_STOP)) {
        level |= PWR_EVNT_LPM_IN_L2;
    }
    s->glue_regs[PWR_EVNT_IRQ_STAT / 4] |= level & ~s->pwr_level;
    s->pwr_level = level;
    qemu_set_irq(s->pwr_irq, !!(s->glue_regs[PWR_EVNT_IRQ_STAT / 4] &
                                s->glue_regs[PWR_EVNT_IRQ_MASK / 4]));
}

/* Events */

static void qcom_dwc3_event(QcomDwc3State *s, uint32_t event)
{
    uint32_t size = s->evt_size & 0xfffc;
    uint64_t addr = deposit64(s->evt_adr[0], 32, 32, s->evt_adr[1]);

    trace_qcom_dwc3_event(event);
    if (!addr || !size || s->evt_count + 4 > size) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: event 0x%08x lost\n", __func__,
                      event);
        return;
    }
    stl_le_dma(qcom_dwc3_as(s), addr + s->evt_pos, event,
               MEMTXATTRS_UNSPECIFIED);
    s->evt_pos = (s->evt_pos + 4) % size;
    s->evt_count += 4;
    qcom_dwc3_update_irq(s);
}

static void qcom_dwc3_device_event(QcomDwc3State *s, unsigned type,
                                   unsigned info)
{
    if (s->dev_regs[DEVTEN / 4] & BIT(type)) {
        qcom_dwc3_event(s, 1 | type << 8 | info << 16);
    }
}

static void qcom_dwc3_ep_event(QcomDwc3State *s, unsigned n, unsigned type,
                               unsigned status, unsigned param)
{
    qcom_dwc3_event(s, n << 1 | type << 6 | status << 12 | param << 16);
}

/* TRBs */

/* The TRB the endpoint works on, after links; false if it is software's */
static bool qcom_dwc3_trb(QcomDwc3State *s, QcomDwc3Ep *ep, Trb *trb)
{
    /* A ring of links only would hang the machine */
    for (int i = 0; i < 256; i++) {
        uint32_t w[4];

        if (dma_memory_read(qcom_dwc3_as(s), ep->trb, w, sizeof(w),
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        trb->addr = ep->trb;
        trb->bp[0] = le32_to_cpu(w[0]);
        trb->bp[1] = le32_to_cpu(w[1]);
        trb->size = le32_to_cpu(w[2]);
        trb->ctrl = le32_to_cpu(w[3]);
        if (!(trb->ctrl & TRB_HWO)) {
            return false;
        }
        if (TRB_TYPE(trb->ctrl) != TRBCTL_LINK) {
            return true;
        }
        ep->trb = deposit64(trb->bp[0], 32, 32, trb->bp[1]);
        ep->done = 0;
    }
    return false;
}

static uint64_t trb_buffer(const Trb *trb)
{
    return deposit64(trb->bp[0], 32, 32, trb->bp[1]);
}

/*
 * The controller is done with a TRB: give it back, go to the next one, and
 * tell software if it asked to know.
 */
static void qcom_dwc3_trb_done(QcomDwc3State *s, unsigned n, Trb *trb,
                               bool is_short)
{
    QcomDwc3Ep *ep = &s->ep[n];
    uint32_t left = (trb->size & TRB_SIZE_MASK) - ep->done;
    uint32_t ctrl = trb->ctrl;
    uint32_t status = 0;

    stl_le_dma(qcom_dwc3_as(s), trb->addr + 8,
               (trb->size & ~TRB_SIZE_MASK) | left, MEMTXATTRS_UNSPECIFIED);
    stl_le_dma(qcom_dwc3_as(s), trb->addr + 12, ctrl & ~TRB_HWO,
               MEMTXATTRS_UNSPECIFIED);
    trace_qcom_dwc3_trb(n, trb->addr, ep->done, ctrl);
    ep->trb += TRB_SIZE;
    ep->done = 0;

    /* A short packet ends the chain: the rest of it stays as it is */
    if (is_short) {
        Trb next = *trb;

        while ((next.ctrl & TRB_CHN) && qcom_dwc3_trb(s, ep, &next)) {
            ctrl = next.ctrl;
            ep->trb += TRB_SIZE;
        }
        status |= STATUS_SHORT;
    }
    if (ctrl & TRB_IOC) {
        status |= STATUS_IOC;
    }
    if (ctrl & TRB_LST) {
        ep->active = false;
        qcom_dwc3_ep_event(s, n, DEPEVT_XFERCOMPLETE, status | STATUS_LST, 0);
    } else if ((ctrl & TRB_IOC) || (is_short && (ctrl & TRB_ISP_IMI))) {
        qcom_dwc3_ep_event(s, n, ep->events & DEPCFG_XFER_IN_PROGRESS
                                 ? DEPEVT_XFERINPROGRESS : DEPEVT_XFERCOMPLETE,
                           status, 0);
    }
}

/* Endpoints other than 0 */

static void qcom_dwc3_finish(QcomDwc3State *s, QcomDwc3Ep *ep,
                             GadgetStatus status, const uint8_t *data,
                             size_t len)
{
    GadgetDone *done = ep->host_done;

    ep->host_done = NULL;
    done(s->host, status, data, len);
}

/* Data from the host, in packets, into the TRBs */
static void qcom_dwc3_out(QcomDwc3State *s, unsigned n)
{
    QcomDwc3Ep *ep = &s->ep[n];
    Trb trb;

    while (ep->host_done && ep->active && !ep->stalled &&
           qcom_dwc3_trb(s, ep, &trb)) {
        uint32_t size = trb.size & TRB_SIZE_MASK;
        size_t chunk = MIN(ep->host_len - ep->host_pos, size - ep->done);

        if (dma_memory_write(qcom_dwc3_as(s), trb_buffer(&trb) + ep->done,
                             ep->host_data + ep->host_pos, chunk,
                             MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad buffer\n", __func__);
        }
        ep->done += chunk;
        ep->host_pos += chunk;
        if (ep->done == size) {
            qcom_dwc3_trb_done(s, n, &trb, false);
            if (ep->host_pos < ep->host_len || ep->host_zlp) {
                continue;
            }
        } else if (ep->host_pos == ep->host_len &&
                   (ep->host_len % ep->packet || ep->host_zlp)) {
            /* The last packet is short, or one of no bytes */
            ep->host_zlp = false;
            qcom_dwc3_trb_done(s, n, &trb, true);
        }
        if (ep->host_pos == ep->host_len && !ep->host_zlp) {
            qcom_dwc3_finish(s, ep, GADGET_OK, NULL, 0);
        }
    }
}

/*
 * Data for the host, from the TRBs. The host's transfer ends with a short
 * packet, and at the end of a chain, since this host passes on a stream.
 */
static void qcom_dwc3_in(QcomDwc3State *s, unsigned n)
{
    QcomDwc3Ep *ep = &s->ep[n];
    Trb trb;

    while (ep->host_done && ep->active && !ep->stalled &&
           qcom_dwc3_trb(s, ep, &trb)) {
        uint32_t size = trb.size & TRB_SIZE_MASK;
        size_t chunk = MIN(ep->host_len - ep->host_pos, size - ep->done);
        bool end;

        if (dma_memory_read(qcom_dwc3_as(s), trb_buffer(&trb) + ep->done,
                            (uint8_t *)ep->host_data + ep->host_pos, chunk,
                            MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: bad buffer\n", __func__);
        }
        ep->done += chunk;
        ep->host_pos += chunk;
        if (ep->done < size) {
            /* The host's buffer is full: the rest goes with its next one */
            qcom_dwc3_finish(s, ep, GADGET_OK, ep->host_data, ep->host_pos);
            break;
        }
        end = !(trb.ctrl & TRB_CHN) || size % ep->packet || !size;
        qcom_dwc3_trb_done(s, n, &trb, false);
        if (end) {
            qcom_dwc3_finish(s, ep, GADGET_OK, ep->host_data, ep->host_pos);
        }
    }
}

/* Control transfers */

static void qcom_dwc3_control(QcomDwc3State *s)
{
    for (;;) {
        bool in = s->setup[0] & 0x80;
        uint16_t length = lduw_le_p(s->setup + 6);
        unsigned n;
        QcomDwc3Ep *ep;
        Trb trb;

        switch (s->ctrl_phase) {
        case CTRL_SETUP:
            ep = &s->ep[0];
            if (!ep->active || !qcom_dwc3_trb(s, ep, &trb)) {
                return;
            }
            trace_qcom_dwc3_setup(ldq_le_p(s->setup));
            /* A setup packet ends a stall of the control endpoint */
            s->ep[0].stalled = s->ep[1].stalled = false;
            dma_memory_write(qcom_dwc3_as(s), trb_buffer(&trb), s->setup, 8,
                             MEMTXATTRS_UNSPECIFIED);
            ep->done = 8;
            s->ctrl_phase = length ? CTRL_DATA : CTRL_STATUS;
            s->ctrl_not_ready = false;
            if (!in) {
                s->ctrl_len = 0;
            }
            qcom_dwc3_trb_done(s, 0, &trb, false);
            break;

        case CTRL_DATA:
            n = in;
            ep = &s->ep[n];
            if (!ep->active) {
                if (!s->ctrl_not_ready) {
                    s->ctrl_not_ready = true;
                    qcom_dwc3_ep_event(s, n, DEPEVT_XFERNOTREADY,
                                       STATUS_CONTROL_DATA, 0);
                }
                return;
            }
            if (!qcom_dwc3_trb(s, ep, &trb)) {
                return;
            }
            {
                uint32_t size = trb.size & TRB_SIZE_MASK;
                uint32_t chunk = MIN(size, length - s->ctrl_len);

                if (in) {
                    dma_memory_read(qcom_dwc3_as(s), trb_buffer(&trb),
                                    s->ctrl_buf + s->ctrl_len, chunk,
                                    MEMTXATTRS_UNSPECIFIED);
                } else {
                    dma_memory_write(qcom_dwc3_as(s), trb_buffer(&trb),
                                     s->ctrl_buf + s->ctrl_len, chunk,
                                     MEMTXATTRS_UNSPECIFIED);
                }
                s->ctrl_len += chunk;
                ep->done = chunk;
                if (!(trb.ctrl & TRB_CHN) || s->ctrl_len == length) {
                    s->ctrl_phase = CTRL_STATUS;
                    s->ctrl_not_ready = false;
                }
                qcom_dwc3_trb_done(s, n, &trb, chunk < size);
            }
            break;

        case CTRL_STATUS:
            /* In the other direction than the data, or IN without data */
            n = !(length && in);
            ep = &s->ep[n];
            if (!ep->active) {
                if (!s->ctrl_not_ready) {
                    s->ctrl_not_ready = true;
                    qcom_dwc3_ep_event(s, n, DEPEVT_XFERNOTREADY,
                                       STATUS_CONTROL_STATUS, 0);
                }
                return;
            }
            if (!qcom_dwc3_trb(s, ep, &trb)) {
                return;
            }
            s->ctrl_phase = CTRL_IDLE;
            qcom_dwc3_trb_done(s, n, &trb, false);
            {
                GadgetDone *done = s->ctrl_done;

                s->ctrl_done = NULL;
                done(s->host, GADGET_OK, s->ctrl_buf, in ? s->ctrl_len : 0);
            }
            return;

        default:
            return;
        }
    }
}

static void qcom_dwc3_stall_control(QcomDwc3State *s)
{
    if (s->ctrl_phase == CTRL_DATA || s->ctrl_phase == CTRL_STATUS) {
        GadgetDone *done = s->ctrl_done;

        trace_qcom_dwc3_stall(0);
        s->ctrl_phase = CTRL_IDLE;
        s->ctrl_done = NULL;
        done(s->host, GADGET_STALL, NULL, 0);
    }
}

static void qcom_dwc3_kick(QcomDwc3State *s, unsigned n)
{
    if (n <= 1) {
        qcom_dwc3_control(s);
    } else if (n & 1) {
        qcom_dwc3_in(s, n);
    } else {
        qcom_dwc3_out(s, n);
    }
}

/* The cable's host */

static void qcom_dwc3_drop(QcomDwc3State *s)
{
    for (int i = 0; i < QCOM_DWC3_EPS; i++) {
        s->ep[i].host_done = NULL;
    }
    s->ctrl_done = NULL;
    s->ctrl_phase = CTRL_IDLE;
}

static void qcom_dwc3_port_reset(void *udc)
{
    QcomDwc3State *s = udc;

    qcom_dwc3_drop(s);
    s->link = true;
    s->dev_regs[DCFG / 4] &= ~(0x7f << 3);
    qcom_dwc3_device_event(s, DEVT_RESET, 0);
    qcom_dwc3_device_event(s, DEVT_CONNECT_DONE, 0);
}

static void qcom_dwc3_port_disconnect(void *udc)
{
    QcomDwc3State *s = udc;

    qcom_dwc3_drop(s);
    if (s->link && (s->dev_regs[DCTL / 4] & DCTL_RUN_STOP)) {
        qcom_dwc3_device_event(s, DEVT_DISCONNECT, 0);
    }
    s->link = false;
}

static void qcom_dwc3_port_control(void *udc, const uint8_t *setup,
                                   const uint8_t *data, GadgetDone *done)
{
    QcomDwc3State *s = udc;
    uint16_t length = MIN(lduw_le_p(setup + 6), sizeof(s->ctrl_buf));

    memcpy(s->setup, setup, 8);
    stw_le_p(s->setup + 6, length);
    if (!(setup[0] & 0x80) && length) {
        memcpy(s->ctrl_buf, data, length);
    }
    s->ctrl_len = 0;
    s->ctrl_done = done;
    s->ctrl_phase = CTRL_SETUP;
    qcom_dwc3_control(s);
}

static void qcom_dwc3_port_out(void *udc, unsigned ep, const uint8_t *data,
                               size_t len, bool zlp, GadgetDone *done)
{
    QcomDwc3State *s = udc;
    unsigned n = ep * 2;

    if (n >= QCOM_DWC3_EPS) {
        done(s->host, GADGET_STALL, NULL, 0);
        return;
    }
    s->ep[n].host_data = data;
    s->ep[n].host_len = len;
    s->ep[n].host_pos = 0;
    s->ep[n].host_zlp = zlp && !(len % s->ep[n].packet);
    s->ep[n].host_done = done;
    qcom_dwc3_out(s, n);
}

static void qcom_dwc3_port_in(void *udc, unsigned ep, size_t max,
                              GadgetDone *done)
{
    QcomDwc3State *s = udc;
    unsigned n = ep * 2 + 1;
    static uint8_t buf[QCOM_DWC3_EPS][64 * KiB];

    if (n >= QCOM_DWC3_EPS) {
        done(s->host, GADGET_STALL, NULL, 0);
        return;
    }
    s->ep[n].host_data = buf[n];
    s->ep[n].host_len = MIN(max, sizeof(buf[n]));
    s->ep[n].host_pos = 0;
    s->ep[n].host_done = done;
    qcom_dwc3_in(s, n);
}

static const GadgetPortOps qcom_dwc3_port_ops = {
    .reset = qcom_dwc3_port_reset,
    .disconnect = qcom_dwc3_port_disconnect,
    .control = qcom_dwc3_port_control,
    .out = qcom_dwc3_port_out,
    .in = qcom_dwc3_port_in,
};

/* Registers */

static void qcom_dwc3_ep_command(QcomDwc3State *s, unsigned n, uint32_t *cmd)
{
    QcomDwc3Ep *ep = &s->ep[n];
    uint32_t base = DEP_BASE + n * 16;
    uint32_t par0 = s->dev_regs[(base + DEPCMDPAR0) / 4];
    uint32_t par1 = s->dev_regs[(base + DEPCMDPAR1) / 4];
    unsigned type = *cmd & CMD_TYPE_MASK;

    trace_qcom_dwc3_ep_command(n, *cmd, par0, par1);
    *cmd &= ~(CMD_ACT | CMD_STATUS_MASK);
    switch (type) {
    case EP_SETEPCONFIG:
        ep->packet = extract32(par0, 3, 11) ?: (n <= 1 ? EP0_PACKET
                                                       : BULK_PACKET);
        ep->events = par1;
        break;
    case EP_SETSTALL:
        ep->stalled = true;
        if (n <= 1) {
            qcom_dwc3_stall_control(s);
        } else if (ep->host_done) {
            trace_qcom_dwc3_stall(n);
            qcom_dwc3_finish(s, ep, GADGET_STALL, NULL, 0);
        }
        break;
    case EP_CLEARSTALL:
        ep->stalled = false;
        break;
    case EP_STARTTRANSFER:
        ep->trb = deposit64(par1, 32, 32, par0);
        ep->done = 0;
        ep->active = true;
        /* The transfer's resource is the endpoint's */
        *cmd = deposit32(*cmd, CMD_PARAM_SHIFT, 7, n);
        break;
    case EP_ENDTRANSFER:
        ep->active = false;
        ep->done = 0;
        break;
    }
    if (*cmd & CMD_IOC) {
        qcom_dwc3_ep_event(s, n, DEPEVT_EPCMDCMPLT, 0, type << 8);
    }
    if (type == EP_STARTTRANSFER || type == EP_UPDATETRANSFER ||
        type == EP_CLEARSTALL) {
        qcom_dwc3_kick(s, n);
    }
}

static void qcom_dwc3_soft_reset(QcomDwc3State *s)
{
    memset(s->dev_regs, 0, sizeof(s->dev_regs));
    memset(s->ep, 0, sizeof(s->ep));
    for (int i = 0; i < QCOM_DWC3_EPS; i++) {
        s->ep[i].packet = i <= 1 ? EP0_PACKET : BULK_PACKET;
    }
    s->ctrl_phase = CTRL_IDLE;
    s->ctrl_done = NULL;
}

static uint64_t qcom_dwc3_dev_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomDwc3State *s = opaque;
    bool run = s->dev_regs[DCTL / 4] & DCTL_RUN_STOP;

    if (offset == DSTS) {
        if (!run) {
            return DSTS_RXFIFOEMPTY | DSTS_LINK_SS_DIS | DSTS_DEVCTRLHLT;
        }
        return DSTS_RXFIFOEMPTY | DSTS_HIGHSPEED |
               (s->link ? DSTS_LINK_U0 : DSTS_LINK_RX_DET);
    }
    return s->dev_regs[offset / 4];
}

static void qcom_dwc3_dev_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    QcomDwc3State *s = opaque;
    uint32_t v = value;
    bool run = s->dev_regs[DCTL / 4] & DCTL_RUN_STOP;

    switch (offset) {
    case DCTL:
        if (v & DCTL_CSFTRST) {
            qcom_dwc3_soft_reset(s);
            v = 0;
        }
        s->dev_regs[DCTL / 4] = v;
        if (run != !!(v & DCTL_RUN_STOP)) {
            if (run) {
                /* Software stops: nothing is on the bus any more */
                qcom_dwc3_drop(s);
                s->link = false;
            }
            if (s->host) {
                gadget_host_pullup(s->host, v & DCTL_RUN_STOP);
            }
        }
        qcom_dwc3_update_pwr(s);
        return;
    case DSTS:
        return;
    case DGCMD:
        v &= ~(CMD_ACT | CMD_STATUS_MASK);
        break;
    case DEP_BASE ... DEPCMD_LAST:
        /*
         * Update Transfer also works without CmdAct, as a command which
         * doesn't respond (databook 2.60a, 6.3.2.5.6)
         */
        if ((offset & 0xf) == DEPCMD &&
            (offset - DEP_BASE) / 16 < QCOM_DWC3_EPS &&
            ((v & CMD_ACT) || (v & CMD_TYPE_MASK) == EP_UPDATETRANSFER)) {
            s->dev_regs[offset / 4] = v;
            qcom_dwc3_ep_command(s, (offset - DEP_BASE) / 16, &v);
        } else if ((offset & 0xf) == DEPCMD) {
            v &= ~(CMD_ACT | CMD_STATUS_MASK);
        }
        break;
    }
    s->dev_regs[offset / 4] = v;
    qcom_dwc3_update_pwr(s);
}

static const MemoryRegionOps qcom_dwc3_dev_ops = {
    .read = qcom_dwc3_dev_read,
    .write = qcom_dwc3_dev_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t qcom_dwc3_evt_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomDwc3State *s = opaque;

    switch (offset) {
    case GEVNTADRLO:
    case GEVNTADRHI:
        return s->evt_adr[offset / 4];
    case GEVNTSIZ:
        return s->evt_size;
    default:
        return s->evt_count;
    }
}

static void qcom_dwc3_evt_write(void *opaque, hwaddr offset, uint64_t value,
                                unsigned size)
{
    QcomDwc3State *s = opaque;

    switch (offset) {
    case GEVNTADRLO:
    case GEVNTADRHI:
        /* A new buffer is filled from its start */
        s->evt_adr[offset / 4] = value;
        s->evt_pos = 0;
        s->evt_count = 0;
        break;
    case GEVNTSIZ:
        s->evt_size = value & (GEVNTSIZ_INTMASK | 0xffff);
        break;
    default:
        /* Software has handled this many bytes */
        s->evt_count -= MIN(value & 0xfffc, s->evt_count);
        break;
    }
    qcom_dwc3_update_irq(s);
}

static const MemoryRegionOps qcom_dwc3_evt_ops = {
    .read = qcom_dwc3_evt_read,
    .write = qcom_dwc3_evt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static uint64_t qcom_dwc3_glue_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomDwc3State *s = opaque;

    if (offset == PWR_EVNT_IRQ_STAT) {
        /* The generic model doesn't tell about changes of its registers */
        qcom_dwc3_update_pwr(s);
    }
    return s->glue_regs[offset / 4];
}

static void qcom_dwc3_glue_write(void *opaque, hwaddr offset, uint64_t value,
                                 unsigned size)
{
    QcomDwc3State *s = opaque;

    if (offset == PWR_EVNT_IRQ_STAT) {
        s->glue_regs[offset / 4] &= ~value;
    } else {
        s->glue_regs[offset / 4] = value;
    }
    qcom_dwc3_update_pwr(s);
}

static const MemoryRegionOps qcom_dwc3_glue_ops = {
    .read = qcom_dwc3_glue_read,
    .write = qcom_dwc3_glue_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void qcom_dwc3_reset(DeviceState *dev)
{
    QcomDwc3State *s = QCOM_DWC3(dev);

    qcom_dwc3_soft_reset(s);
    memset(s->glue_regs, 0, sizeof(s->glue_regs));
    s->pwr_level = 0;
    memset(s->evt_adr, 0, sizeof(s->evt_adr));
    s->evt_size = s->evt_pos = s->evt_count = 0;
    s->link = false;
}

static void qcom_dwc3_realize(DeviceState *dev, Error **errp)
{
    QcomDwc3State *s = QCOM_DWC3(dev);

    if (!sysbus_realize(SYS_BUS_DEVICE(&s->dwc3), errp)) {
        return;
    }
    s->dwc3.regs[GHWPARAMS7] = RAM1_DEPTH;
    memory_region_add_subregion(&s->container, 0,
                                sysbus_mmio_get_region(
                                    SYS_BUS_DEVICE(&s->dwc3), 0));
    memory_region_add_subregion_overlap(&s->container, DEV_BASE, &s->dev_iomem,
                                        1);
    memory_region_add_subregion_overlap(&s->container, EVT_BASE, &s->evt_iomem,
                                        1);
    memory_region_add_subregion(&s->container, GLUE_BASE, &s->glue_iomem);
    sysbus_connect_irq(SYS_BUS_DEVICE(&s->dwc3.sysbus_xhci), 0,
                       qdev_get_gpio_in_named(dev, "xhci", 0));
    if (s->host) {
        gadget_host_attach(s->host, &qcom_dwc3_port_ops, s);
    }
}

static void qcom_dwc3_init(Object *obj)
{
    QcomDwc3State *s = QCOM_DWC3(obj);

    object_initialize_child(obj, "dwc3", &s->dwc3, TYPE_USB_DWC3);
    s->dwc3.cfg.mode = MODE_DRD;
    qdev_prop_set_uint32(DEVICE(&s->dwc3.sysbus_xhci), "intrs", 1);
    object_property_add_alias(obj, "dma", OBJECT(&s->dwc3.sysbus_xhci), "dma");

    memory_region_init(&s->container, obj, TYPE_QCOM_DWC3, QCOM_DWC3_SIZE);
    memory_region_init_io(&s->dev_iomem, obj, &qcom_dwc3_dev_ops, s,
                          "qcom-dwc3.device", QCOM_DWC3_DEV_SIZE);
    memory_region_init_io(&s->evt_iomem, obj, &qcom_dwc3_evt_ops, s,
                          "qcom-dwc3.events", 0x10);
    memory_region_init_io(&s->glue_iomem, obj, &qcom_dwc3_glue_ops, s,
                          "qcom-dwc3.glue", QCOM_DWC3_GLUE_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->container);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->pwr_irq);
    qdev_init_gpio_in_named(DEVICE(obj), qcom_dwc3_xhci_irq, "xhci", 1);
}

static int qcom_dwc3_post_load(void *opaque, int version_id)
{
    /* The host's transfers are not in snapshots; it plugs in again */
    qcom_dwc3_drop(opaque);
    return 0;
}

static const VMStateDescription vmstate_qcom_dwc3_ep = {
    .name = "qcom-dwc3-ep",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_BOOL(active, QcomDwc3Ep),
        VMSTATE_BOOL(stalled, QcomDwc3Ep),
        VMSTATE_UINT64(trb, QcomDwc3Ep),
        VMSTATE_UINT32(done, QcomDwc3Ep),
        VMSTATE_UINT32(events, QcomDwc3Ep),
        VMSTATE_UINT16(packet, QcomDwc3Ep),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_qcom_dwc3 = {
    .name = TYPE_QCOM_DWC3,
    .version_id = 2,
    .minimum_version_id = 2,
    .post_load = qcom_dwc3_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(dev_regs, QcomDwc3State, QCOM_DWC3_DEV_SIZE / 4),
        VMSTATE_UINT32_ARRAY(glue_regs, QcomDwc3State,
                             QCOM_DWC3_GLUE_SIZE / 4),
        VMSTATE_UINT32(pwr_level, QcomDwc3State),
        VMSTATE_BOOL(xhci_level, QcomDwc3State),
        VMSTATE_UINT32_ARRAY(evt_adr, QcomDwc3State, 2),
        VMSTATE_UINT32(evt_size, QcomDwc3State),
        VMSTATE_UINT32(evt_pos, QcomDwc3State),
        VMSTATE_UINT32(evt_count, QcomDwc3State),
        VMSTATE_BOOL(link, QcomDwc3State),
        VMSTATE_STRUCT_ARRAY(ep, QcomDwc3State, QCOM_DWC3_EPS, 1,
                             vmstate_qcom_dwc3_ep, QcomDwc3Ep),
        VMSTATE_END_OF_LIST()
    },
};

static const Property qcom_dwc3_properties[] = {
    DEFINE_PROP_LINK("host", QcomDwc3State, host, TYPE_GADGET_HOST,
                     GadgetHost *),
};

static void qcom_dwc3_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm DWC3 USB controller";
    dc->realize = qcom_dwc3_realize;
    dc->vmsd = &vmstate_qcom_dwc3;
    device_class_set_legacy_reset(dc, qcom_dwc3_reset);
    device_class_set_props(dc, qcom_dwc3_properties);
}

static const TypeInfo qcom_dwc3_types[] = {
    {
        .name = TYPE_QCOM_DWC3,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomDwc3State),
        .instance_init = qcom_dwc3_init,
        .class_init = qcom_dwc3_class_init,
    },
};
DEFINE_TYPES(qcom_dwc3_types)
