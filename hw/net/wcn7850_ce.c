/*
 * Qualcomm WCN7850 wireless chip: ring registers and copy engines
 *
 * Host and chip exchange everything but the first messages through rings in
 * the memory of the host. All have the same set of registers: "source" rings,
 * which the host fills, and "destination" rings, which the chip fills.
 *
 * A copy engine has either one source ring, for messages to the chip, or one
 * with empty buffers and one which tells how they were used, for messages to
 * the host.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "system/dma.h"
#include "wcn7850_internal.h"
#include "trace.h"

/* The host keeps the chip awake while it uses the registers of the rings */
#define WCN7850_WAKE            0x3004
#define WCN7850_SCRATCH0        0x1e04040
#define   SCRATCH0_ASLEEP       1
#define   SCRATCH0_AWAKE        2

/* Registers of one ring, from its first one; "head" and "tail" are elsewhere */
#define RING_BASE_LSB           0x00
#define RING_BASE_MSB           0x04    /* and its size */
#define RING_ID                 0x08
#define RING_MISC               0x10
#define   RING_MISC_ENABLE      BIT(6)
#define   RING_MISC_IDLE        BIT(7)
#define SRC_TP_ADDR_LSB         0x1c
#define SRC_TP_ADDR_MSB         0x20
#define DST_HP_ADDR_LSB         0x14
#define DST_HP_ADDR_MSB         0x18
#define RING_MSI1_BASE_LSB      0x48
#define RING_MSI1_BASE_MSB      0x4c
#define   RING_MSI1_ENABLE      BIT(8)
#define RING_MSI1_DATA          0x50

#define RING_HP                 0x0
#define RING_TP                 0x4

/* Copy engines: two pages each, the first one for messages to the chip */
#define CE_STRIDE               0x2000
#define CE_SRC(n)               (WCN7850_CE_BASE + (n) * CE_STRIDE)
#define CE_SRC_PTR(n)           (CE_SRC(n) + 0x400)
#define CE_DST(n)               (CE_SRC(n) + 0x1000)
#define CE_DST_PTR(n)           (CE_SRC(n) + 0x1400)
#define CE_STATUS(n)            (CE_SRC(n) + 0x1058)
#define CE_STATUS_PTR(n)        (CE_SRC(n) + 0x1408)

#define CE_DESC_GATHER          BIT(11)
#define CE_MAX_MESSAGE          (16 * KiB)

static uint32_t *reg(WcnState *s, uint32_t addr)
{
    if (addr >= WCN7850_UMAC_BASE &&
        addr < WCN7850_UMAC_BASE + WCN7850_UMAC_SIZE) {
        return &s->umac[(addr - WCN7850_UMAC_BASE) / 4];
    }
    if (addr >= WCN7850_CE_BASE && addr < WCN7850_CE_BASE + WCN7850_CE_SIZE) {
        return &s->ce[(addr - WCN7850_CE_BASE) / 4];
    }
    if (addr >= WCN7850_CMEM_BASE &&
        addr < WCN7850_CMEM_BASE + WCN7850_CMEM_SIZE) {
        return &s->cmem[(addr - WCN7850_CMEM_BASE) / 4];
    }
    return NULL;
}

static uint64_t reg64(WcnState *s, uint32_t addr)
{
    return deposit64(*reg(s, addr), 32, 8, *reg(s, addr + 4));
}

/* Size of a ring in units of 4 bytes, 0 if it cannot be used */
static uint32_t ring_size(WcnState *s, uint32_t ring, uint32_t ptr,
                          unsigned entry)
{
    uint32_t size = extract32(*reg(s, ring + RING_BASE_MSB), 8, 20);

    if (!(*reg(s, ring + RING_MISC) & RING_MISC_ENABLE) || size % entry ||
        *reg(s, ptr + RING_HP) >= size || *reg(s, ptr + RING_HP) % entry ||
        *reg(s, ptr + RING_TP) >= size || *reg(s, ptr + RING_TP) % entry) {
        return 0;
    }
    return size;
}

static void ring_interrupt(WcnState *s, uint32_t ring)
{
    uint32_t msb = *reg(s, ring + RING_MSI1_BASE_MSB);

    if (msb & RING_MSI1_ENABLE) {
        stl_le_pci_dma(PCI_DEVICE(s),
                       deposit64(*reg(s, ring + RING_MSI1_BASE_LSB), 32, 8,
                                 msb),
                       *reg(s, ring + RING_MSI1_DATA),
                       (MemTxAttrs) { .requester_id =
                                      pci_requester_id(PCI_DEVICE(s)) });
    }
}

bool wcn7850_ring_get(WcnState *s, uint32_t ring, uint32_t ptr, uint32_t *desc,
                      unsigned entry)
{
    uint32_t size = ring_size(s, ring, ptr, entry);
    uint32_t *tp = reg(s, ptr + RING_TP);

    if (!size || *tp == *reg(s, ptr + RING_HP) ||
        pci_dma_read(PCI_DEVICE(s), reg64(s, ring + RING_BASE_LSB) + *tp * 4,
                     desc, entry * 4)) {
        return false;
    }
    for (unsigned i = 0; i < entry; i++) {
        le32_to_cpus(&desc[i]);
    }
    *tp = (*tp + entry) % size;
    return true;
}

void wcn7850_ring_got(WcnState *s, uint32_t ring, uint32_t ptr)
{
    uint64_t addr = reg64(s, ring + SRC_TP_ADDR_LSB);

    if (addr) {
        stl_le_pci_dma(PCI_DEVICE(s), addr, *reg(s, ptr + RING_TP),
                       MEMTXATTRS_UNSPECIFIED);
    }
    ring_interrupt(s, ring);
}

bool wcn7850_ring_has_space(WcnState *s, uint32_t ring, uint32_t ptr,
                            unsigned entry)
{
    uint32_t size = ring_size(s, ring, ptr, entry);

    return size && (*reg(s, ptr + RING_HP) + entry) % size !=
                   *reg(s, ptr + RING_TP);
}

bool wcn7850_ring_put(WcnState *s, uint32_t ring, uint32_t ptr,
                      const uint32_t *desc, unsigned entry)
{
    uint32_t size = ring_size(s, ring, ptr, entry);
    uint32_t *hp = reg(s, ptr + RING_HP);
    uint32_t data[WCN7850_MAX_DESC];
    uint32_t next;

    assert(entry <= ARRAY_SIZE(data));
    if (!wcn7850_ring_has_space(s, ring, ptr, entry)) {
        return false;
    }
    next = (*hp + entry) % size;
    for (unsigned i = 0; i < entry; i++) {
        data[i] = cpu_to_le32(desc[i]);
    }
    pci_dma_write(PCI_DEVICE(s), reg64(s, ring + RING_BASE_LSB) + *hp * 4, data,
                  entry * 4);
    *hp = next;
    stl_le_pci_dma(PCI_DEVICE(s), reg64(s, ring + DST_HP_ADDR_LSB), next,
                   MEMTXATTRS_UNSPECIFIED);
    ring_interrupt(s, ring);
    return true;
}

/* Messages from the host, which may be in several pieces */
static void ce_receive(WcnState *s, unsigned ce)
{
    g_autofree uint8_t *msg = NULL;
    uint32_t desc[4];
    size_t len = 0;
    bool any = false;

    while (wcn7850_ring_get(s, CE_SRC(ce), CE_SRC_PTR(ce), desc,
                            ARRAY_SIZE(desc))) {
        uint64_t addr = deposit64(desc[0], 32, 8, desc[1]);
        uint32_t size = extract32(desc[1], 16, 16);

        any = true;
        if (!msg) {
            msg = g_malloc(CE_MAX_MESSAGE);
        }
        size = MIN(size, CE_MAX_MESSAGE - len);
        if (pci_dma_read(PCI_DEVICE(s), addr, msg + len, size)) {
            qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: copy engine %u: bad "
                          "address 0x%" PRIx64 "\n", ce, addr);
            len = 0;
            continue;
        }
        len += size;
        if (!(desc[1] & CE_DESC_GATHER)) {
            trace_wcn7850_ce_receive(ce, len);
            wcn7850_htc_receive(s, ce, msg, len);
            len = 0;
        }
    }
    if (any) {
        wcn7850_ring_got(s, CE_SRC(ce), CE_SRC_PTR(ce));
    }
}

/* Give waiting messages to the host while there are buffers for them */
static void ce_flush(WcnState *s, unsigned ce)
{
    Fifo8 *queue = &s->ce_queue[ce];

    while (!fifo8_is_empty(queue)) {
        uint32_t hp = *reg(s, CE_STATUS_PTR(ce) + RING_HP);
        g_autofree uint8_t *msg = NULL;
        uint32_t desc[2], status[4];
        uint32_t len;

        if (!ring_size(s, CE_STATUS(ce), CE_STATUS_PTR(ce),
                       ARRAY_SIZE(status)) ||
            !wcn7850_ring_get(s, CE_DST(ce), CE_DST_PTR(ce), desc,
                              ARRAY_SIZE(desc))) {
            return;
        }
        wcn7850_ring_got(s, CE_DST(ce), CE_DST_PTR(ce));
        fifo8_pop_buf(queue, (uint8_t *)&len, sizeof(len));
        msg = g_malloc(len);
        fifo8_pop_buf(queue, msg, len);
        pci_dma_write(PCI_DEVICE(s), deposit64(desc[0], 32, 8, desc[1]), msg,
                      len);
        if (hp == 0) {
            s->ce_loop[ce]++;
        }
        status[0] = len << 16;
        status[1] = 0;
        status[2] = 0;
        status[3] = deposit32(*reg(s, CE_STATUS(ce) + RING_ID) << 12, 28, 4,
                              s->ce_loop[ce]);
        trace_wcn7850_ce_send(ce, len);
        wcn7850_ring_put(s, CE_STATUS(ce), CE_STATUS_PTR(ce), status,
                         ARRAY_SIZE(status));
    }
}

void wcn7850_ce_send(WcnState *s, unsigned ce, const void *data, uint32_t len)
{
    Fifo8 *queue = &s->ce_queue[ce];

    if (fifo8_num_free(queue) < len + sizeof(len)) {
        qemu_log_mask(LOG_GUEST_ERROR, "wcn7850: copy engine %u: the host "
                      "takes no messages\n", ce);
        return;
    }
    fifo8_push_all(queue, (uint8_t *)&len, sizeof(len));
    fifo8_push_all(queue, data, len);
    qemu_bh_schedule(s->ring_bh);
}

static void ring_work(void *opaque)
{
    WcnState *s = opaque;

    if (s->mode == WCN7850_MODE_OFF) {
        return;
    }
    for (unsigned i = 0; i < WCN7850_CES; i++) {
        if (s->ce_out & BIT(i)) {
            s->ce_out &= ~BIT(i);
            ce_receive(s, i);
        }
        ce_flush(s, i);
    }
    wcn7850_dp_work(s);
}

bool wcn7850_reg_read(WcnState *s, uint32_t addr, uint32_t *value)
{
    uint32_t *r = reg(s, addr);

    if (addr == WCN7850_SCRATCH0) {
        *value = s->force_wake ? SCRATCH0_AWAKE : SCRATCH0_ASLEEP;
        return true;
    }
    if (!r) {
        return false;
    }
    *value = *r;
    if (addr >= WCN7850_CE_BASE && (addr % CE_STRIDE == RING_MISC ||
        addr % CE_STRIDE == CE_DST(0) % CE_STRIDE + RING_MISC ||
        addr % CE_STRIDE == CE_STATUS(0) % CE_STRIDE + RING_MISC)) {
        *value |= RING_MISC_IDLE;
    }
    return true;
}

bool wcn7850_reg_write(WcnState *s, uint32_t addr, uint32_t value)
{
    uint32_t *r = reg(s, addr);

    if (addr == WCN7850_WAKE) {
        s->force_wake = value & 1;
        return true;
    }
    if (!r) {
        return false;
    }
    *r = value;
    if (addr >= WCN7850_CE_BASE) {
        unsigned ce = (addr - WCN7850_CE_BASE) / CE_STRIDE;

        if (addr == CE_SRC_PTR(ce) + RING_HP) {
            s->ce_out |= BIT(ce);
            qemu_bh_schedule(s->ring_bh);
        } else if (addr == CE_DST_PTR(ce) + RING_HP ||
                   addr == CE_STATUS_PTR(ce) + RING_TP) {
            qemu_bh_schedule(s->ring_bh);
        } else if (addr == CE_STATUS(ce) + RING_MISC) {
            s->ce_loop[ce] = 0;
        }
    } else if (addr >= WCN7850_UMAC_BASE) {
        qemu_bh_schedule(s->ring_bh);
    }
    return true;
}

void wcn7850_shadow_config(WcnState *s, const uint8_t *addrs, unsigned count)
{
    memset(s->shadow, 0, sizeof(s->shadow));
    for (unsigned i = 0; i < MIN(count, WCN7850_SHADOW_REGS); i++) {
        s->shadow[i] = ldl_le_p(addrs + i * 4);
        trace_wcn7850_shadow(i, s->shadow[i]);
    }
}

void wcn7850_shadow_write(WcnState *s, unsigned index, uint32_t value)
{
    trace_wcn7850_write(s->shadow[index], value);
    if (!s->shadow[index] ||
        !wcn7850_reg_write(s, s->shadow[index], value)) {
        qemu_log_mask(LOG_UNIMP, "wcn7850: write of 0x%x to shadow register "
                      "%u (0x%08x)\n", value, index, s->shadow[index]);
    }
}

void wcn7850_ce_reset(WcnState *s)
{
    memset(s->umac, 0, sizeof(s->umac));
    memset(s->ce, 0, sizeof(s->ce));
    memset(s->cmem, 0, sizeof(s->cmem));
    memset(s->ce_loop, 0, sizeof(s->ce_loop));
    s->ce_out = 0;
    s->force_wake = false;
    for (unsigned i = 0; i < WCN7850_CES; i++) {
        fifo8_reset(&s->ce_queue[i]);
    }
}

void wcn7850_ce_init(WcnState *s)
{
    s->ring_bh = qemu_bh_new_guarded(ring_work, s,
                                     &DEVICE(s)->mem_reentrancy_guard);
    for (unsigned i = 0; i < WCN7850_CES; i++) {
        fifo8_create(&s->ce_queue[i], WCN7850_CE_QUEUE);
    }
}

void wcn7850_ce_exit(WcnState *s)
{
    qemu_bh_delete(s->ring_bh);
    for (unsigned i = 0; i < WCN7850_CES; i++) {
        fifo8_destroy(&s->ce_queue[i]);
    }
}
