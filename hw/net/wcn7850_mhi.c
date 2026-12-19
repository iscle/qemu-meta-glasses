/*
 * Qualcomm WCN7850 wireless chip: modem host interface (MHI)
 *
 * The host loads the firmware through this interface, and then exchanges
 * messages with it over channels. Each channel is a ring of descriptors in the
 * memory of the host. The chip reports completions, and its own state, in event
 * rings.
 *
 * The register layout and the states are from Linux (drivers/bus/mhi).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "wcn7850_internal.h"
#include "trace.h"

#define R(offset)               (s->mhi[(offset) / 4])

#define MHIREGLEN               0x00
#define MHIVER                  0x08
#define MHICFG                  0x10
#define CHDBOFF                 0x18
#define ERDBOFF                 0x20
#define BHIOFF                  0x28
#define BHIEOFF                 0x2c
#define MHICTRL                 0x38
#define   MHICTRL_RESET         BIT(1)
#define MHISTATUS               0x48
#define   MHISTATUS_READY       BIT(0)
#define CCABAP                  0x58
#define ECABAP                  0x60
#define CRCBAP                  0x68
#define CRDB                    0x70

/* Boot interface */
#define BHI                     0x200
#define BHI_VERSION_MINOR       (BHI + 0x00)
#define BHI_VERSION_MAJOR       (BHI + 0x04)
#define BHI_IMGADDR             (BHI + 0x08)
#define BHI_IMGSIZE             (BHI + 0x10)
#define BHI_IMGTXDB             (BHI + 0x18)
#define BHI_INTVEC              (BHI + 0x20)
#define SOC_HW_VERSION          (BHI + 0x24)
#define BHI_EXECENV             (BHI + 0x28)
#define BHI_STATUS              (BHI + 0x2c)
#define   BHI_STATUS_ERROR      (3u << 30)
#define   BHI_STATUS_SUCCESS    (2u << 30)
#define BHI_SERIALNU            (BHI + 0x40)

/* Extension of it, for an image in several pieces */
#define BHIE                    0x324
#define BHIE_TXVECADDR          (BHIE + 0x2c)
#define BHIE_TXVECSIZE          (BHIE + 0x34)
#define BHIE_TXVECDB            (BHIE + 0x3c)
#define BHIE_TXVECSTATUS        (BHIE + 0x44)

/* Doorbells, 64 bits each */
#define CHDB                    0x400
#define ERDB                    0x800

/* Family 4, device 0x17, version 2.0 */
#define HW_VERSION              0x40170200

enum { STATE_RESET = 0, STATE_READY = 1, STATE_M0 = 2, STATE_M3 = 5 };

/* Execution environments */
enum { EE_PBL = 0, EE_SBL = 1, EE_AMSS = 2 };

/* Time which the stages of the firmware take to start. These are assumed. */
#define SBL_BOOT_NS             (20 * SCALE_MS)
#define AMSS_BOOT_NS            (100 * SCALE_MS)

/* The image is several megabytes. This keeps a bad guest from hanging us. */
#define MAX_IMAGE_SIZE          (32 * MiB)

/* Ring elements */
#define ELEMENT_SIZE            16
#define CMD_RESET_CHAN          16
#define CMD_STOP_CHAN           17
#define CMD_START_CHAN          18
#define TRE_CHAIN               BIT(0)
#define TRE_IEOB                BIT(8)
#define TRE_IEOT                BIT(9)
#define EV_STATE_CHANGE         0x20
#define EV_CMD_COMPLETION       0x21
#define EV_TRANSFER             0x22
#define EV_EE                   0x40
#define CC_SUCCESS              1
#define CC_EOT                  2
#define CC_OVERFLOW             3
#define CC_EOB                  4

/* Contexts of the rings, in the memory of the host */
typedef struct QEMU_PACKED RingContext {
    uint32_t config;
    uint32_t type;
    uint32_t index;             /* Event ring, or interrupt vector of it */
    uint64_t base;
    uint64_t size;
    uint64_t rp;
    uint64_t wp;
} RingContext;

#define CTX_CHAN_STATE_MASK     0xff
enum { CHAN_DISABLED = 0, CHAN_RUNNING = 2, CHAN_STOP = 4 };

typedef struct QEMU_PACKED RingElement {
    uint64_t ptr;
    uint32_t dword[2];
} RingElement;

static uint64_t reg64(WcnState *s, hwaddr offset)
{
    return deposit64(R(offset), 32, 32, R(offset + 4));
}

static bool ring_valid(uint64_t base, uint64_t size, uint64_t p)
{
    return size && size <= 1 * MiB && !(size % ELEMENT_SIZE) && p >= base &&
           p - base < size && !((p - base) % ELEMENT_SIZE);
}

static uint64_t ring_next(uint64_t base, uint64_t size, uint64_t p)
{
    p += ELEMENT_SIZE;
    return p == base + size ? base : p;
}

static void post_event(WcnState *s, unsigned ring, RingElement ev)
{
    hwaddr addr = reg64(s, ECABAP) + ring * sizeof(RingContext);
    uint64_t base, size, rp, wp, next;
    RingContext ctx;

    if (pci_dma_read(PCI_DEVICE(s), addr, &ctx, sizeof(ctx))) {
        return;
    }
    base = le64_to_cpu(ctx.base);
    size = le64_to_cpu(ctx.size);
    rp = le64_to_cpu(ctx.rp);
    wp = le64_to_cpu(ctx.wp);
    if (!ring_valid(base, size, rp)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: event ring %u is not set up\n",
                      __func__, ring);
        return;
    }
    next = ring_next(base, size, rp);
    if (next == wp) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: event ring %u is full\n",
                      __func__, ring);
        return;
    }
    trace_wcn7850_mhi_event(ring, ev.ptr, ev.dword[0], ev.dword[1]);
    ev.ptr = cpu_to_le64(ev.ptr);
    ev.dword[0] = cpu_to_le32(ev.dword[0]);
    ev.dword[1] = cpu_to_le32(ev.dword[1]);
    pci_dma_write(PCI_DEVICE(s), rp, &ev, sizeof(ev));
    next = cpu_to_le64(next);
    pci_dma_write(PCI_DEVICE(s), addr + offsetof(RingContext, rp), &next,
                  sizeof(next));
    if (msi_enabled(PCI_DEVICE(s))) {
        msi_notify(PCI_DEVICE(s), le32_to_cpu(ctx.index) % WCN7850_VECTORS);
    }
}

static unsigned mhi_state(WcnState *s)
{
    return extract32(R(MHISTATUS), 8, 8);
}

bool wcn7850_mhi_in_m3(WcnState *s)
{
    return mhi_state(s) == STATE_M3;
}

static void set_state(WcnState *s, unsigned state)
{
    trace_wcn7850_mhi_state(state);
    R(MHISTATUS) = deposit32(R(MHISTATUS), 8, 8, state);
}

static void bhi_interrupt(WcnState *s)
{
    if (msi_enabled(PCI_DEVICE(s))) {
        msi_notify(PCI_DEVICE(s), R(BHI_INTVEC) % WCN7850_VECTORS);
    }
}

static void announce_ee(WcnState *s)
{
    if (s->ee_event_pending && mhi_state(s) == STATE_M0) {
        s->ee_event_pending = false;
        post_event(s, 0, (RingElement) {
            .dword = { s->ee << 24, EV_EE << 16 },
        });
    }
}

static void set_ee(WcnState *s, unsigned ee)
{
    trace_wcn7850_mhi_ee(ee);
    s->ee = ee;
    R(BHI_EXECENV) = ee;
    s->ee_event_pending = true;
}

static void stop_channels(WcnState *s)
{
    for (int i = 0; i < MHI_CHANNELS; i++) {
        s->chan[i].running = false;
    }
}

/* What the host does with the reset bit; the firmware keeps running */
static void interface_reset(WcnState *s)
{
    stop_channels(s);
    s->cmd_rp = 0;
    set_state(s, STATE_RESET);
    R(MHICTRL) = 0;
    R(BHI_INTVEC) = 0;
    if (s->ee != EE_PBL) {
        set_state(s, STATE_READY);
        R(MHISTATUS) |= MHISTATUS_READY;
        s->ee_event_pending = true;
    }
}

static void boot_timer_expired(void *opaque)
{
    WcnState *s = opaque;

    if (s->ee == EE_PBL) {
        set_ee(s, EE_SBL);
        interface_reset(s);
    } else {
        set_ee(s, EE_AMSS);
        announce_ee(s);
    }
}

static void load_sbl(WcnState *s)
{
    char magic[4] = "";

    R(BHI_STATUS) = BHI_STATUS_ERROR;
    if (s->ee == EE_PBL && R(BHI_IMGSIZE) >= sizeof(magic) &&
        !pci_dma_read(PCI_DEVICE(s), reg64(s, BHI_IMGADDR), magic,
                      sizeof(magic)) &&
        !memcmp(magic, "\x7f" "ELF", 4)) {
        R(BHI_STATUS) = BHI_STATUS_SUCCESS;
        timer_mod(&s->boot_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + SBL_BOOT_NS);
    }
    trace_wcn7850_load("SBL", R(BHI_IMGSIZE), R(BHI_STATUS));
    bhi_interrupt(s);
}

/*
 * The firmware is not executed, but it is transferred, and the version which
 * is reported comes from it.
 */
static bool transfer_image(WcnState *s, uint64_t *total)
{
    static const char tag[] = "QC_IMAGE_VERSION_STRING=";
    uint64_t table = reg64(s, BHIE_TXVECADDR);
    unsigned entries = R(BHIE_TXVECSIZE) / 16;
    g_autoptr(GByteArray) image = g_byte_array_new();
    const char *found;

    *total = 0;
    for (unsigned i = 0; i < entries; i++) {
        uint64_t entry[2];
        uint64_t size;

        if (pci_dma_read(PCI_DEVICE(s), table + i * 16, entry, 16)) {
            return false;
        }
        size = le64_to_cpu(entry[1]);
        if (size > MAX_IMAGE_SIZE - image->len) {
            return false;
        }
        g_byte_array_set_size(image, image->len + size);
        if (pci_dma_read(PCI_DEVICE(s), le64_to_cpu(entry[0]),
                         image->data + image->len - size, size)) {
            return false;
        }
    }
    *total = image->len;
    if (image->len < 4 || memcmp(image->data, "\x7f" "ELF", 4)) {
        return false;
    }
    g_byte_array_append(image, (const uint8_t *)"", 1);
    found = memmem(image->data, image->len, tag, strlen(tag));
    if (found) {
        g_strlcpy((char *)s->fw_version, found + strlen(tag),
                  sizeof(s->fw_version));
    }
    return true;
}

static void load_amss(WcnState *s)
{
    uint32_t sequence = extract32(R(BHIE_TXVECDB), 0, 30);
    uint64_t size = 0;
    bool ok = s->ee == EE_SBL && transfer_image(s, &size);

    R(BHIE_TXVECSTATUS) = sequence | (ok ? BHI_STATUS_SUCCESS :
                                           BHI_STATUS_ERROR);
    trace_wcn7850_load("AMSS", size, R(BHIE_TXVECSTATUS));
    if (ok) {
        timer_mod(&s->boot_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + AMSS_BOOT_NS);
    }
    bhi_interrupt(s);
}

static void request_state(WcnState *s, unsigned state)
{
    if (state != STATE_M0 && state != STATE_M3) {
        return;
    }
    if (s->ee == EE_PBL || state == mhi_state(s)) {
        return;
    }
    set_state(s, state);
    post_event(s, 0, (RingElement) {
        .dword = { state << 24, EV_STATE_CHANGE << 16 },
    });
    announce_ee(s);
}

/* Commands */

static hwaddr chan_context(WcnState *s, unsigned ch)
{
    return reg64(s, CCABAP) + ch * sizeof(RingContext);
}

static void set_chan_state(WcnState *s, unsigned ch, unsigned state)
{
    uint8_t byte = state;

    pci_dma_write(PCI_DEVICE(s), chan_context(s, ch), &byte, 1);
}

static bool start_channel(WcnState *s, unsigned ch)
{
    MhiChannel *c = &s->chan[ch];
    RingContext ctx;

    if (pci_dma_read(PCI_DEVICE(s), chan_context(s, ch), &ctx, sizeof(ctx))) {
        return false;
    }
    c->event_ring = le32_to_cpu(ctx.index);
    c->base = le64_to_cpu(ctx.base);
    c->size = le64_to_cpu(ctx.size);
    c->rp = c->wp = le64_to_cpu(ctx.rp);
    c->running = ring_valid(c->base, c->size, c->rp);
    if (c->running) {
        set_chan_state(s, ch, CHAN_RUNNING);
    }
    return c->running;
}

static void run_commands(WcnState *s, uint64_t wp)
{
    hwaddr addr = reg64(s, CRCBAP);
    uint64_t base, size, rp;
    RingContext ctx;

    if (pci_dma_read(PCI_DEVICE(s), addr, &ctx, sizeof(ctx))) {
        return;
    }
    base = le64_to_cpu(ctx.base);
    size = le64_to_cpu(ctx.size);
    rp = s->cmd_rp ?: le64_to_cpu(ctx.rp);
    if (!ring_valid(base, size, rp) || !ring_valid(base, size, wp)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad command ring\n", __func__);
        return;
    }
    while (rp != wp) {
        unsigned ch, cmd, code = CC_SUCCESS;
        uint64_t next = ring_next(base, size, rp);
        uint64_t next_le = cpu_to_le64(next);
        RingElement el;

        if (pci_dma_read(PCI_DEVICE(s), rp, &el, sizeof(el))) {
            return;
        }
        ch = extract32(le32_to_cpu(el.dword[1]), 24, 8);
        cmd = extract32(le32_to_cpu(el.dword[1]), 16, 8);
        trace_wcn7850_mhi_command(cmd, ch);
        if (ch >= MHI_CHANNELS) {
            code = 0x11;
        } else if (cmd == CMD_START_CHAN) {
            code = start_channel(s, ch) ? CC_SUCCESS : 0x11;
        } else if (cmd == CMD_STOP_CHAN || cmd == CMD_RESET_CHAN) {
            s->chan[ch].running = false;
            set_chan_state(s, ch, cmd == CMD_STOP_CHAN ? CHAN_STOP :
                                                         CHAN_DISABLED);
        }
        s->cmd_rp = next;
        pci_dma_write(PCI_DEVICE(s), addr + offsetof(RingContext, rp),
                      &next_le, sizeof(next_le));
        post_event(s, 0, (RingElement) {
            .ptr = rp,
            .dword = { code << 24, EV_CMD_COMPLETION << 16 },
        });
        rp = next;
    }
}

/* Channels */

static void complete_element(WcnState *s, unsigned ch, unsigned code,
                             unsigned len)
{
    MhiChannel *c = &s->chan[ch];
    uint64_t element = c->rp;
    uint64_t rp;

    c->rp = ring_next(c->base, c->size, c->rp);
    rp = cpu_to_le64(c->rp);
    pci_dma_write(PCI_DEVICE(s),
                  chan_context(s, ch) + offsetof(RingContext, rp), &rp,
                  sizeof(rp));
    if (code) {
        post_event(s, c->event_ring, (RingElement) {
            .ptr = element,
            .dword = { code << 24 | len, ch << 24 | EV_TRANSFER << 16 },
        });
    }
}

static void run_channel(WcnState *s, unsigned ch)
{
    MhiChannel *c = &s->chan[ch];
    g_autoptr(GByteArray) message = g_byte_array_new();

    while (c->running && c->rp != c->wp) {
        unsigned len, code = 0;
        RingElement el;
        uint32_t flags;

        if (pci_dma_read(PCI_DEVICE(s), c->rp, &el, sizeof(el))) {
            return;
        }
        len = extract32(le32_to_cpu(el.dword[0]), 0, 16);
        flags = le32_to_cpu(el.dword[1]);
        if (message->len + len <= MHI_MAX_TRANSFER) {
            g_byte_array_set_size(message, message->len + len);
            pci_dma_read(PCI_DEVICE(s), le64_to_cpu(el.ptr),
                         message->data + message->len - len, len);
        }
        if (!(flags & TRE_CHAIN)) {
            code = flags & TRE_IEOT ? CC_EOT : 0;
        } else if (flags & TRE_IEOB) {
            code = CC_EOB;
        }
        complete_element(s, ch, code, len);
        if (!(flags & TRE_CHAIN)) {
            if (ch == MHI_IPCR_TX) {
                wcn7850_ipcr_receive(s, message->data, message->len);
            } else {
                qemu_log_mask(LOG_UNIMP, "wcn7850: message on channel %u\n",
                              ch);
            }
            g_byte_array_set_size(message, 0);
        }
    }
}

bool wcn7850_mhi_can_send(WcnState *s, unsigned ch)
{
    return s->chan[ch].running && s->chan[ch].rp != s->chan[ch].wp;
}

bool wcn7850_mhi_send(WcnState *s, unsigned ch, const void *data, size_t len)
{
    MhiChannel *c = &s->chan[ch];
    RingElement el;
    unsigned size;

    if (!wcn7850_mhi_can_send(s, ch) ||
        pci_dma_read(PCI_DEVICE(s), c->rp, &el, sizeof(el))) {
        return false;
    }
    size = extract32(le32_to_cpu(el.dword[0]), 0, 16);
    pci_dma_write(PCI_DEVICE(s), le64_to_cpu(el.ptr), data, MIN(len, size));
    complete_element(s, ch, len > size ? CC_OVERFLOW : CC_EOT, MIN(len, size));
    return true;
}

static void doorbell(WcnState *s, hwaddr offset)
{
    uint64_t value = reg64(s, offset);
    unsigned ch = (offset - CHDB) / 8;

    if (offset >= ERDB || ch >= MHI_CHANNELS) {
        return;
    }
    /* The last one, which keeps the link awake, is no channel */
    if (ch == MHI_CHANNELS - 1 || !s->chan[ch].running) {
        return;
    }
    if (!ring_valid(s->chan[ch].base, s->chan[ch].size, value)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: bad pointer for channel %u\n",
                      __func__, ch);
        return;
    }
    s->chan[ch].wp = value;
    if (ch % 2 == 0) {
        run_channel(s, ch);
    } else if (ch == MHI_IPCR_RX) {
        wcn7850_ipcr_ready(s);
    }
}

static uint64_t mhi_read(void *opaque, hwaddr offset, unsigned size)
{
    WcnState *s = opaque;

    return R(offset) >> (offset % 4 * 8);
}

static void mhi_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    WcnState *s = opaque;

    if (size < 4) {
        value = deposit32(R(offset), offset % 4 * 8, size * 8, value);
        offset = QEMU_ALIGN_DOWN(offset, 4);
    }
    if (offset >= WCN7850_SHADOW_BASE) {
        wcn7850_shadow_write(s, (offset - WCN7850_SHADOW_BASE) / 4, value);
        return;
    }
    trace_wcn7850_mhi_write(offset, value);
    switch (offset) {
    case MHIREGLEN ... MHIVER:
    case CHDBOFF ... BHIEOFF:
    case MHISTATUS:
    case BHI_VERSION_MINOR ... BHI_VERSION_MAJOR:
    case SOC_HW_VERSION:
    case BHI_EXECENV:
    case BHI_SERIALNU:
    case BHIE_TXVECSTATUS:
        return;
    }
    R(offset) = value;
    switch (offset) {
    case MHICTRL:
        if (value & MHICTRL_RESET) {
            interface_reset(s);
        } else {
            request_state(s, extract32(value, 8, 8));
        }
        break;
    case CRDB:
        run_commands(s, reg64(s, CRDB));
        break;
    case BHI_IMGTXDB:
        load_sbl(s);
        break;
    case BHIE_TXVECDB:
        load_amss(s);
        break;
    case CHDB ... ERDB + 0xff:
        if (!(offset & 4)) {
            doorbell(s, offset);
        }
        break;
    }
}

static const MemoryRegionOps mhi_ops = {
    .read = mhi_read,
    .write = mhi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* The host clears some registers byte by byte */
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 4 },
};

void wcn7850_mhi_reset(WcnState *s)
{
    timer_del(&s->boot_timer);
    memset(s->mhi, 0, sizeof(s->mhi));
    stop_channels(s);
    s->cmd_rp = 0;
    s->ee = EE_PBL;
    s->ee_event_pending = false;
    memset(s->fw_version, 0, sizeof(s->fw_version));
    R(MHIREGLEN) = MHI_SIZE;
    R(MHIVER) = 0x01000000;
    R(MHICFG) = MHI_CHANNELS;
    R(CHDBOFF) = CHDB;
    R(ERDBOFF) = ERDB;
    R(BHIOFF) = BHI;
    R(BHIEOFF) = BHIE;
    R(BHI_VERSION_MAJOR) = 1;
    R(SOC_HW_VERSION) = HW_VERSION;
    R(BHI_SERIALNU) = 0x12345678;
}

void wcn7850_mhi_init(WcnState *s)
{
    memory_region_init_io(&s->mhi_mr, OBJECT(s), &mhi_ops, s, "wcn7850-mhi",
                          MHI_SIZE);
    timer_init_ns(&s->boot_timer, QEMU_CLOCK_VIRTUAL, boot_timer_expired, s);
}
