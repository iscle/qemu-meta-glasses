/*
 * eMMC command queueing host controller interface (CQHCI) 5.1
 *
 * Software puts up to 32 tasks into a list in memory and rings a doorbell.
 * The engine sends the tasks to the queue of the card, asks the card which of
 * them are ready, and transfers the data of these. The last slot can be for
 * direct commands instead. JEDEC JESD84-B51 annex B has the details.
 *
 * Tasks are complete as soon as the engine runs. Interrupts are not coalesced.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/sd/cqhci.h"
#include "hw/sd/sd.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "sdhci-internal.h"
#include "trace.h"

#define CQVER                   0x00
#define   CQVER_5_1             0x510
#define CQCAP                   0x04
#define   CAP_CRYPTO            BIT(28)
#define   CAP_TIMER_1MHZ        (3 << 12 | 1)   /* 1 MHz */
#define CQCFG                   0x08
#define   CFG_ENABLE            BIT(0)
#define   CFG_CRYPTO            BIT(1)
#define   CFG_TASK_DESC_128     BIT(8)
#define   CFG_DCMD              BIT(12)
#define CQCTL                   0x0c
#define   CTL_HALT              BIT(0)
#define   CTL_CLEAR_ALL         BIT(8)
#define CQIS                    0x10
#define   IS_HALTED             BIT(0)
#define   IS_COMPLETE           BIT(1)
#define   IS_RESPONSE_ERROR     BIT(2)
#define   IS_TASK_CLEARED       BIT(3)
#define   IS_CRYPTO_ERROR       BIT(4)
#define   IS_CRYPTO_CFG_ERROR   BIT(5)
#define   IS_ALL                0x3f
#define CQISTE                  0x14
#define CQISGE                  0x18
#define CQIC                    0x1c
#define CQTDLBA                 0x20
#define CQTDLBAU                0x24
#define CQTDBR                  0x28
#define CQTCN                   0x2c
#define CQDQS                   0x30
#define CQDPT                   0x34
#define CQTCLR                  0x38
#define CQTDPE                  0x3c
#define CQSSC1                  0x40
#define   SSC1_RESET            0x00011000
#define CQSSC2                  0x44
#define CQCRDCT                 0x48
#define CQRMEM                  0x50
#define   RMEM_RESET            0xfdf9a080
#define CQTERRI                 0x54
#define   TERRI_CMD_VALID       BIT(15)
#define   TERRI_DATA_VALID      BIT(31)
#define CQCRI                   0x58
#define CQCRA                   0x5c
#define CQCCAP                  0x100
#define CQCRYPTOCAP             0x104

#define NUM_SLOTS               32
#define DCMD_SLOT               31

/* Attributes of descriptors */
#define DESC_VALID              BIT(0)
#define DESC_END                BIT(1)
#define DESC_INT                BIT(2)
#define DESC_ACT(x)             extract32(x, 3, 3)
#define   ACT_NOP               0
#define   ACT_TRANSFER          4
#define   ACT_TASK              5
#define   ACT_LINK              6

/* Descriptor of a data transfer task */
#define TASK_FORCED_PROG(x)     extract64(x, 6, 1)
#define TASK_CONTEXT(x)         extract64(x, 7, 4)
#define TASK_TAG(x)             extract64(x, 11, 1)
#define TASK_READ(x)            extract64(x, 12, 1)
#define TASK_PRIORITY(x)        extract64(x, 13, 1)
#define TASK_RELIABLE(x)        extract64(x, 15, 1)
#define TASK_BLOCKS(x)          extract64(x, 16, 16)
#define TASK_ADDR(x)            extract64(x, 32, 32)
/* Its upper half */
#define TASK_DUN(x)             extract64(x, 0, 32)
#define TASK_CRYPTO_SLOT(x)     extract64(x, 32, 8)
#define TASK_CRYPTO_ENABLE(x)   extract64(x, 47, 1)

/* Descriptor of a direct command task */
#define DCMD_INDEX(x)           extract64(x, 16, 6)
#define DCMD_RESP_TYPE(x)       extract64(x, 23, 2)
#define DCMD_ARG(x)             extract64(x, 32, 32)

#define BLOCK_SIZE              512
/* More links than this in a row are an error */
#define MAX_LINKS               1024

#define REG(s, r)               ((s)->regs[(r) / 4])

/* The data of a task: position in the list of transfer descriptors */
typedef struct {
    CQHCIState *s;
    uint64_t desc;
    uint64_t addr;
    uint32_t left;
    bool end;
} CQHCIData;

static void cqhci_update_irq(CQHCIState *s)
{
    REG(s, CQIS) &= REG(s, CQISTE);
    qemu_set_irq(s->irq, !!(REG(s, CQIS) & REG(s, CQISGE)));
}

static bool cqhci_running(CQHCIState *s)
{
    return (REG(s, CQCFG) & CFG_ENABLE) && !(REG(s, CQCTL) & CTL_HALT);
}

/* The host controller selects the size of addresses for both */
static bool cqhci_dma64(CQHCIState *s)
{
    return SDHC_DMA_TYPE(s->sdhci->hostctl1) == SDHC_CTRL_ADMA2_64;
}

static bool cqhci_dma_read(CQHCIState *s, uint64_t addr, void *buf, size_t len)
{
    return dma_memory_read(s->sdhci->dma_as, addr, buf, len,
                           MEMTXATTRS_UNSPECIFIED) == MEMTX_OK;
}

/* Send a command; returns false if there was no response or an error in it */
static bool cqhci_command(CQHCIState *s, unsigned slot, uint8_t cmd,
                          uint32_t arg, uint32_t *resp)
{
    SDRequest req = { .cmd = cmd, .arg = arg };
    uint8_t buf[16];
    size_t len = sdbus_do_command(&s->sdhci->sdbus, &req, buf, sizeof(buf));
    uint32_t val = len >= 4 ? ldl_be_p(buf) : 0;

    trace_cqhci_command(slot, cmd, arg, len, val);
    REG(s, CQCRI) = cmd;
    REG(s, CQCRA) = val;
    if (resp) {
        *resp = val;
    }
    if (len && (cmd == 13 || !(val & REG(s, CQRMEM)))) {
        return true;
    }
    REG(s, CQTERRI) = deposit32(REG(s, CQTERRI), 0, 16,
                                TERRI_CMD_VALID | slot << 8 | cmd);
    REG(s, CQIS) |= IS_RESPONSE_ERROR;
    return false;
}

static uint64_t cqhci_slot_addr(CQHCIState *s, unsigned slot)
{
    unsigned size = REG(s, CQCFG) & CFG_TASK_DESC_128 ? 16 : 8;

    size += cqhci_dma64(s) ? 16 : 8;
    return ((uint64_t)REG(s, CQTDLBAU) << 32 | REG(s, CQTDLBA)) + slot * size;
}

/* An error in the descriptors or of the bus stops the engine */
static void cqhci_data_error(CQHCIState *s, unsigned slot, uint8_t cmd)
{
    SDHCIState *hc = s->sdhci;

    qemu_log_mask(LOG_GUEST_ERROR, "cqhci: data error in task %u\n", slot);
    REG(s, CQTDPE) |= BIT(slot);
    REG(s, CQTERRI) = deposit32(REG(s, CQTERRI), 16, 16,
                                (TERRI_DATA_VALID >> 16) | slot << 8 | cmd);
    REG(s, CQCTL) |= CTL_HALT;
    if (hc->errintstsen & SDHC_EISEN_ADMAERR) {
        hc->errintsts |= SDHC_EIS_ADMAERR;
        hc->norintsts |= SDHC_NIS_ERR;
        if (hc->errintsigen & SDHC_EISEN_ADMAERR) {
            qemu_irq_raise(hc->irq);
        }
    }
}

/* Advance to the next transfer descriptor if the current one is done */
static bool cqhci_data_next(CQHCIData *d)
{
    CQHCIState *s = d->s;
    bool dma64 = cqhci_dma64(s);

    for (int i = 0; !d->left && !d->end && i < MAX_LINKS; i++) {
        uint32_t w[4] = {};
        uint64_t addr;

        if (!cqhci_dma_read(s, d->desc, w, dma64 ? 12 : 8)) {
            return false;
        }
        w[0] = le32_to_cpu(w[0]);
        addr = (uint64_t)le32_to_cpu(w[2]) << 32 | le32_to_cpu(w[1]);
        if (!(w[0] & DESC_VALID)) {
            return false;
        }
        switch (DESC_ACT(w[0])) {
        case ACT_LINK:
            d->desc = addr;
            continue;
        case ACT_TRANSFER:
            d->addr = addr;
            d->left = extract32(w[0], 16, 16) ?: 64 * KiB;
            break;
        case ACT_NOP:
            break;
        default:
            return false;
        }
        d->end = w[0] & DESC_END;
        d->desc += dma64 ? 16 : 8;
    }
    return d->left;
}

/* Copy between memory and buf */
static bool cqhci_data_copy(CQHCIData *d, uint8_t *buf, size_t len,
                            DMADirection dir)
{
    while (len) {
        size_t n;

        if (!cqhci_data_next(d)) {
            return false;
        }
        n = MIN(len, d->left);
        if (dma_memory_rw(d->s->sdhci->dma_as, d->addr, buf, n, dir,
                          MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            return false;
        }
        d->addr += n;
        d->left -= n;
        buf += n;
        len -= n;
    }
    return true;
}

/* Returns true if the task has completed */
static bool cqhci_transfer(CQHCIState *s, unsigned slot, const uint64_t *task)
{
    CQHCICryptoIfClass *cc = NULL;
    SDBus *bus = &s->sdhci->sdbus;
    size_t left = TASK_BLOCKS(task[0]) * BLOCK_SIZE;
    unsigned crypto_slot = TASK_CRYPTO_SLOT(task[1]);
    uint64_t dun = TASK_DUN(task[1]);
    bool read = TASK_READ(task[0]);
    uint8_t cmd = read ? 46 : 47;
    size_t unit = 4 * KiB;
    g_autofree uint8_t *buf = NULL;
    CQHCIData d = {
        .s = s,
        .desc = cqhci_slot_addr(s, slot) +
                (REG(s, CQCFG) & CFG_TASK_DESC_128 ? 16 : 8),
    };

    if (s->crypto && (REG(s, CQCFG) & CFG_CRYPTO) &&
        (REG(s, CQCFG) & CFG_TASK_DESC_128) && TASK_CRYPTO_ENABLE(task[1])) {
        cc = CQHCI_CRYPTO_IF_GET_CLASS(s->crypto);
        unit = cc->data_unit_size(s->crypto, crypto_slot);
        if (!unit || left % unit) {
            qemu_log_mask(LOG_GUEST_ERROR,
                          "%s: cannot %s %zu bytes at sector %" PRIu64 " in data "
                          "units of %zu bytes\n", TYPE_CQHCI,
                          read ? "decrypt" : "encrypt", left,
                          TASK_ADDR(task[0]), unit);
            REG(s, CQTDPE) |= BIT(slot);
            REG(s, CQIS) |= IS_CRYPTO_CFG_ERROR;
            REG(s, CQCTL) |= CTL_HALT;
            return false;
        }
    }

    if (!cqhci_command(s, slot, cmd, slot << 16, NULL)) {
        return false;
    }
    trace_cqhci_transfer(slot, read ? "read" : "write", TASK_ADDR(task[0]),
                         TASK_BLOCKS(task[0]), cc ? crypto_slot : -1, dun);

    buf = g_malloc(unit);
    while (left) {
        size_t len = MIN(left, unit);

        if (read) {
            sdbus_read_data(bus, buf, len);
            if (cc && !cc->crypt(s->crypto, crypto_slot, dun, false, buf,
                                 len)) {
                goto crypto_error;
            }
            if (!cqhci_data_copy(&d, buf, len, DMA_DIRECTION_FROM_DEVICE)) {
                goto data_error;
            }
        } else {
            if (!cqhci_data_copy(&d, buf, len, DMA_DIRECTION_TO_DEVICE)) {
                goto data_error;
            }
            if (cc && !cc->crypt(s->crypto, crypto_slot, dun, true, buf,
                                 len)) {
                goto crypto_error;
            }
            sdbus_write_data(bus, buf, len);
        }
        dun++;
        left -= len;
    }
    return true;

crypto_error:
    REG(s, CQTDPE) |= BIT(slot);
    REG(s, CQIS) |= IS_CRYPTO_ERROR;
    REG(s, CQCTL) |= CTL_HALT;
    return false;

data_error:
    cqhci_data_error(s, slot, cmd);
    return false;
}

static void cqhci_complete(CQHCIState *s, unsigned slot, uint32_t attr)
{
    REG(s, CQTDBR) &= ~BIT(slot);
    REG(s, CQDQS) &= ~BIT(slot);
    REG(s, CQDPT) &= ~BIT(slot);
    REG(s, CQTCN) |= BIT(slot);
    if (attr & DESC_INT) {
        REG(s, CQIS) |= IS_COMPLETE;
    }
}

static bool cqhci_fetch(CQHCIState *s, unsigned slot, uint64_t *task)
{
    bool wide = REG(s, CQCFG) & CFG_TASK_DESC_128;

    task[1] = 0;
    if (!cqhci_dma_read(s, cqhci_slot_addr(s, slot), task, wide ? 16 : 8)) {
        return false;
    }
    task[0] = le64_to_cpu(task[0]);
    task[1] = le64_to_cpu(task[1]);
    return (task[0] & DESC_VALID) && DESC_ACT(task[0]) == ACT_TASK;
}

static bool cqhci_queue_task(CQHCIState *s, unsigned slot, uint64_t task)
{
    uint32_t arg = TASK_BLOCKS(task) | slot << 16 |
                   TASK_PRIORITY(task) << 23 | TASK_FORCED_PROG(task) << 24 |
                   TASK_CONTEXT(task) << 25 | TASK_TAG(task) << 29 |
                   TASK_READ(task) << 30 | TASK_RELIABLE(task) << 31;

    return cqhci_command(s, slot, 44, arg, NULL) &&
           cqhci_command(s, slot, 45, TASK_ADDR(task), NULL);
}

static void cqhci_run(void *opaque)
{
    CQHCIState *s = opaque;
    uint64_t task[NUM_SLOTS][2];
    uint32_t queue, ready;
    bool dcmd = false;

    if (!cqhci_running(s)) {
        return;
    }

    /* Queue all new tasks */
    queue = REG(s, CQTDBR) & ~REG(s, CQDPT);
    if ((REG(s, CQCFG) & CFG_DCMD) && (queue & BIT(DCMD_SLOT))) {
        queue &= ~BIT(DCMD_SLOT);
        dcmd = true;
    }
    while (queue) {
        unsigned slot = ctz32(queue);

        queue &= queue - 1;
        if (!cqhci_fetch(s, slot, task[slot])) {
            cqhci_data_error(s, slot, 44);
            goto out;
        }
        if (!cqhci_queue_task(s, slot, task[slot][0])) {
            goto out;
        }
        REG(s, CQDPT) |= BIT(slot);
    }

    /* Execute those which are ready: the card says that of all of them */
    if (REG(s, CQDPT)) {
        if (!cqhci_command(s, ctz32(REG(s, CQDPT)), 13,
                           REG(s, CQSSC2) << 16 | BIT(15), &REG(s, CQDQS))) {
            goto out;
        }
    }
    ready = REG(s, CQDPT) & REG(s, CQDQS);
    while (ready) {
        unsigned slot = ctz32(ready);

        ready &= ready - 1;
        /* It may have been queued before the engine was halted */
        if (!cqhci_fetch(s, slot, task[slot])) {
            cqhci_data_error(s, slot, 46);
            goto out;
        }
        if (!cqhci_transfer(s, slot, task[slot])) {
            goto out;
        }
        cqhci_complete(s, slot, task[slot][0]);
    }

    /* After the data, as the command may ask for the queue to be empty */
    if (dcmd) {
        uint64_t *desc = task[DCMD_SLOT];

        if (!cqhci_fetch(s, DCMD_SLOT, desc)) {
            cqhci_data_error(s, DCMD_SLOT, 0);
            goto out;
        }
        /* The type of the response is 0 for none */
        if (!cqhci_command(s, DCMD_SLOT, DCMD_INDEX(desc[0]),
                           DCMD_ARG(desc[0]), &REG(s, CQCRDCT)) &&
            DCMD_RESP_TYPE(desc[0])) {
            goto out;
        }
        cqhci_complete(s, DCMD_SLOT, desc[0]);
    }
out:
    cqhci_update_irq(s);
}

static void cqhci_clear_tasks(CQHCIState *s, uint32_t tasks)
{
    REG(s, CQTDBR) &= ~tasks;
    REG(s, CQDPT) &= ~tasks;
    REG(s, CQDQS) &= ~tasks;
    REG(s, CQTDPE) &= ~tasks;
}

static uint64_t cqhci_read(void *opaque, hwaddr offset, unsigned size)
{
    CQHCIState *s = opaque;

    return s->regs[offset / 4];
}

static void cqhci_write(void *opaque, hwaddr offset, uint64_t value,
                        unsigned size)
{
    CQHCIState *s = opaque;
    uint32_t old = s->regs[offset / 4];

    trace_cqhci_write(offset, value);
    switch (offset) {
    case CQCFG:
        REG(s, CQCFG) = value & (CFG_ENABLE | CFG_TASK_DESC_128 | CFG_DCMD |
                                 (s->crypto ? CFG_CRYPTO : 0));
        if ((old & CFG_ENABLE) && !(value & CFG_ENABLE)) {
            cqhci_clear_tasks(s, UINT32_MAX);
        }
        break;
    case CQCTL:
        if (value & CTL_CLEAR_ALL) {
            /* Only possible while halted */
            if (REG(s, CQCTL) & CTL_HALT) {
                cqhci_clear_tasks(s, UINT32_MAX);
                REG(s, CQIS) |= IS_TASK_CLEARED;
            }
        }
        REG(s, CQCTL) = value & CTL_HALT;
        if ((value & CTL_HALT) && !(old & CTL_HALT)) {
            REG(s, CQIS) |= IS_HALTED;
        }
        if (!(value & CTL_HALT) && (old & CTL_HALT)) {
            qemu_bh_schedule(s->bh);
        }
        break;
    case CQIS:
        REG(s, CQIS) &= ~value;
        break;
    case CQISTE:
    case CQISGE:
        s->regs[offset / 4] = value & IS_ALL;
        break;
    case CQTDBR:
        if (REG(s, CQCFG) & CFG_ENABLE) {
            REG(s, CQTDBR) |= value;
            REG(s, CQTCN) &= ~value;
            qemu_bh_schedule(s->bh);
        }
        break;
    case CQTCN:
        REG(s, CQTCN) &= ~value;
        break;
    case CQTCLR:
        if (REG(s, CQCTL) & CTL_HALT) {
            cqhci_clear_tasks(s, value);
            REG(s, CQIS) |= IS_TASK_CLEARED;
        }
        break;
    case CQIC:
    case CQTDLBA:
    case CQTDLBAU:
    case CQSSC1:
    case CQSSC2:
    case CQRMEM:
        s->regs[offset / 4] = value;
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "cqhci: write to read-only register 0x%" HWADDR_PRIx
                      "\n", offset);
        break;
    }
    cqhci_update_irq(s);
}

static const MemoryRegionOps cqhci_ops = {
    .read = cqhci_read,
    .write = cqhci_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 4,
    .valid.max_access_size = 4,
};

void cqhci_reset(CQHCIState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    REG(s, CQVER) = CQVER_5_1;
    REG(s, CQCAP) = CAP_TIMER_1MHZ;
    REG(s, CQSSC1) = SSC1_RESET;
    REG(s, CQRMEM) = RMEM_RESET;
    if (s->crypto) {
        REG(s, CQCAP) |= CAP_CRYPTO;
        REG(s, CQCCAP) = 1 | (s->crypto_slots - 1) << 8 |
                         s->crypto_cfg_ptr << 24;
        REG(s, CQCRYPTOCAP) = s->crypto_cap;
    }
    qemu_bh_cancel(s->bh);
    cqhci_update_irq(s);
}

static void cqhci_device_reset(DeviceState *dev)
{
    cqhci_reset(CQHCI(dev));
}

static void cqhci_realize(DeviceState *dev, Error **errp)
{
    CQHCIState *s = CQHCI(dev);

    if (!s->sdhci) {
        error_setg(errp, "sdhci property was not set");
        return;
    }
    if (s->crypto && !s->crypto_slots) {
        error_setg(errp, "crypto-slots must not be zero");
        return;
    }
    s->bh = qemu_bh_new_guarded(cqhci_run, s, &dev->mem_reentrancy_guard);
}

static void cqhci_unrealize(DeviceState *dev)
{
    qemu_bh_delete(CQHCI(dev)->bh);
}

static void cqhci_init(Object *obj)
{
    CQHCIState *s = CQHCI(obj);

    memory_region_init_io(&s->iomem, obj, &cqhci_ops, s, TYPE_CQHCI,
                          CQHCI_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static int cqhci_post_load(void *opaque, int version_id)
{
    CQHCIState *s = opaque;

    /* There may have been a doorbell which the engine didn't see yet */
    qemu_bh_schedule(s->bh);
    return 0;
}

static const VMStateDescription vmstate_cqhci = {
    .name = TYPE_CQHCI,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = cqhci_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, CQHCIState, CQHCI_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property cqhci_properties[] = {
    DEFINE_PROP_LINK("crypto", CQHCIState, crypto, TYPE_CQHCI_CRYPTO_IF,
                     CQHCICryptoIf *),
    DEFINE_PROP_LINK("sdhci", CQHCIState, sdhci, TYPE_SYSBUS_SDHCI,
                     SDHCIState *),
    DEFINE_PROP_UINT8("crypto-slots", CQHCIState, crypto_slots, 32),
    DEFINE_PROP_UINT8("crypto-cfg-ptr", CQHCIState, crypto_cfg_ptr, 0),
    /* AES-256-XTS with data units of 4 KiB */
    DEFINE_PROP_UINT32("crypto-cap", CQHCIState, crypto_cap, 0x00030800),
};

static void cqhci_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "eMMC command queueing engine";
    dc->realize = cqhci_realize;
    dc->unrealize = cqhci_unrealize;
    dc->vmsd = &vmstate_cqhci;
    device_class_set_legacy_reset(dc, cqhci_device_reset);
    device_class_set_props(dc, cqhci_properties);
}

static const TypeInfo cqhci_types[] = {
    {
        .name = TYPE_CQHCI_CRYPTO_IF,
        .parent = TYPE_INTERFACE,
        .class_size = sizeof(CQHCICryptoIfClass),
    },
    {
        .name = TYPE_CQHCI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(CQHCIState),
        .instance_init = cqhci_init,
        .class_init = cqhci_class_init,
    },
};
DEFINE_TYPES(cqhci_types)
