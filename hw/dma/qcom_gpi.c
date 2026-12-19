/*
 * Qualcomm GPI DMA controller (GSI) of a QUPv3 wrapper
 *
 * The controller runs lists of commands and data transfers for the serial
 * engines of the wrapper. There are 12 interfaces (GPII), each with its own
 * registers and interrupt. An interface has two channels, which are rings of
 * transfer ring elements (TRE) in memory: channel 0 has the commands and the
 * data to send, channel 1 the buffers for received data. Completions go to an
 * event ring.
 *
 * On hardware all of this is done by firmware for a sequencer inside of the
 * controller, which the secure world loads. Its instruction set isn't
 * documented, so this implements what the firmware does. As on hardware
 * nothing works until it has been loaded and started.
 *
 * Not implemented: channels for UARTs, message signalled interrupts, interrupt
 * moderation, and the write back of ring pointers to memory.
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
#include "hw/dma/qcom_gpi.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "trace.h"

/* Common registers */
#define GSI_CFG                 0x04000
#define   CFG_ENABLE            BIT(0)
#define GSI_INST_RAM            0x50000

/* Registers of an interface */
#define EE_BASE                 0x10000
#define EE_SIZE                 0x04000
#define EE_CH_CNTXT             0x0000  /* 0x80 for each channel */
#define EE_EV_CNTXT             0x1000  /* 0x80 for each event ring */
#define   CNTXT_0               0x00
#define     CNTXT_0_EL_SIZE(x)  extract32(x, 24, 8)
#define     CNTXT_0_STATE_SHIFT 20
#define     CNTXT_0_STATE_LEN   4
#define   CNTXT_LENGTH          0x04
#define   CNTXT_BASE            0x08    /* 64 bit, as the pointers */
#define   CNTXT_RP              0x10
#define   CNTXT_WP              0x18
#define   CNTXT_SCRATCH_0       0x60
#define     SCRATCH_SE(x)       extract32(x, 0, 3)
#define     SCRATCH_PROTO(x)    extract32(x, 4, 4)
#define EE_CH_DOORBELL          0x2000  /* 8 for each channel */
#define EE_EV_DOORBELL          0x2100
#define EE_STATUS               0x3000
#define   STATUS_ENABLED        BIT(0)
#define EE_CH_CMD               0x3008
#define EE_EV_CMD               0x3010
#define   CMD_OP(x)             extract32(x, 24, 8)
#define   CMD_CH(x)             extract32(x, 0, 8)
#define   CMD_ALLOCATE          0
#define   CMD_START             1
#define   CMD_STOP              2
#define   CMD_RESET             9
#define   CMD_DE_ALLOC          10
#define EE_GENERIC_CMD          0x3018
#define EE_TYPE_IRQ             0x3080
#define   TYPE_CH_CTRL          BIT(0)
#define   TYPE_EV_CTRL          BIT(1)
#define   TYPE_GLOB             BIT(2)
#define   TYPE_IEOB             BIT(3)
#define   TYPE_GENERAL          BIT(6)
#define EE_TYPE_IRQ_MSK         0x3088
#define EE_CH_IRQ               0x3090
#define EE_EV_IRQ               0x3094
#define EE_CH_IRQ_MSK           0x3098
#define EE_EV_IRQ_MSK           0x309c
#define EE_CH_IRQ_CLR           0x30a0
#define EE_EV_IRQ_CLR           0x30a4
#define EE_IEOB_IRQ             0x30b0
#define EE_IEOB_IRQ_MSK         0x30b8
#define EE_IEOB_IRQ_CLR         0x30c0
#define EE_GLOB_IRQ             0x3100
#define EE_GLOB_IRQ_EN          0x3108
#define EE_GLOB_IRQ_CLR         0x3110
#define   GLOB_ERROR            BIT(0)
#define   GLOB_GP_INT1          BIT(1)
#define EE_GSI_IRQ              0x3118
#define EE_GSI_IRQ_EN           0x3120
#define EE_GSI_IRQ_CLR          0x3128
#define EE_SCRATCH_0            0x3400
#define   GENERIC_CMD_SUCCESS   (1 << 5)

#define NUM_CHANNELS            2
#define CH_TX                   0
#define CH_RX                   1

enum {
    STATE_NOT_ALLOCATED,
    STATE_ALLOCATED,
    STATE_STARTED,
    STATE_STOPPED,
    STATE_ERROR = 15,
};

/* Protocols of the serial engines */
#define PROTO_SPI               1
#define PROTO_I2C               3

/* Transfer ring elements: the type and the flags are in the last word */
#define TRE_SIZE                16
#define TRE_CHAIN               BIT(0)
#define TRE_IEOB                BIT(8)
#define TRE_IEOT                BIT(9)
#define TRE_BEI                 BIT(10)
#define TRE_TYPE(x)             extract32(x, 16, 8)
#define   TYPE_DMA              0x10
#define   TYPE_IMMEDIATE_DMA    0x11
#define   TYPE_GO               0x20
#define   TYPE_CONFIG0          0x22
#define   TYPE_LOCK             0x30
#define   TYPE_UNLOCK           0x31
#define TRE_LEN(x)              extract32(x, 0, 24)
#define TRE_IMMEDIATE_LEN(x)    extract32(x, 0, 4)
#define GO_CMD(x)               extract32(x, 0, 5)
#define GO_I2C_ADDR(x)          extract32(x, 8, 7)
#define GO_I2C_STRETCH(x)       extract32(x, 26, 1)

/* Events */
#define EV_XFER_COMPLETE        0x22
#define EV_QUP_NOTIFY           0x31
#define EV_CODE_EOT             2
#define EV_CODE_EOB             4
#define EV_CODE_ERROR           16

/* Longer transfers than this are an error */
#define MAX_TRANSFER            (16 * MiB)

#define EE_REG(s, ee, off) \
    ((s)->regs[(EE_BASE + (ee) * EE_SIZE + (off)) / 4])

static uint64_t ee_reg64(QcomGpiState *s, unsigned ee, hwaddr off)
{
    return (uint64_t)EE_REG(s, ee, off + 4) << 32 | EE_REG(s, ee, off);
}

static void ee_set_reg64(QcomGpiState *s, unsigned ee, hwaddr off, uint64_t v)
{
    EE_REG(s, ee, off) = v;
    EE_REG(s, ee, off + 4) = v >> 32;
}

static hwaddr ch_cntxt(unsigned ch)
{
    return EE_CH_CNTXT + ch * 0x80;
}

static bool gpi_running(QcomGpiState *s)
{
    return (s->regs[GSI_CFG / 4] & CFG_ENABLE) && s->regs[GSI_INST_RAM / 4];
}

static unsigned gpi_state(QcomGpiState *s, unsigned ee, hwaddr cntxt)
{
    return extract32(EE_REG(s, ee, cntxt + CNTXT_0), CNTXT_0_STATE_SHIFT,
                     CNTXT_0_STATE_LEN);
}

static void gpi_set_state(QcomGpiState *s, unsigned ee, hwaddr cntxt,
                          unsigned state)
{
    EE_REG(s, ee, cntxt + CNTXT_0) =
        deposit32(EE_REG(s, ee, cntxt + CNTXT_0), CNTXT_0_STATE_SHIFT,
                  CNTXT_0_STATE_LEN, state);
}

static void gpi_update_irq(QcomGpiState *s, unsigned ee)
{
    uint32_t type = 0;

    if (EE_REG(s, ee, EE_CH_IRQ) & EE_REG(s, ee, EE_CH_IRQ_MSK)) {
        type |= TYPE_CH_CTRL;
    }
    if (EE_REG(s, ee, EE_EV_IRQ) & EE_REG(s, ee, EE_EV_IRQ_MSK)) {
        type |= TYPE_EV_CTRL;
    }
    if (EE_REG(s, ee, EE_GLOB_IRQ) & EE_REG(s, ee, EE_GLOB_IRQ_EN)) {
        type |= TYPE_GLOB;
    }
    if (EE_REG(s, ee, EE_IEOB_IRQ) & EE_REG(s, ee, EE_IEOB_IRQ_MSK)) {
        type |= TYPE_IEOB;
    }
    if (EE_REG(s, ee, EE_GSI_IRQ) & EE_REG(s, ee, EE_GSI_IRQ_EN)) {
        type |= TYPE_GENERAL;
    }
    EE_REG(s, ee, EE_TYPE_IRQ) = type;
    qemu_set_irq(s->irq[ee], !!(type & EE_REG(s, ee, EE_TYPE_IRQ_MSK)));
}

/* Advance a ring pointer by one element */
static uint64_t gpi_ring_next(QcomGpiState *s, unsigned ee, hwaddr cntxt,
                              uint64_t ptr)
{
    uint64_t base = ee_reg64(s, ee, cntxt + CNTXT_BASE);

    ptr += CNTXT_0_EL_SIZE(EE_REG(s, ee, cntxt + CNTXT_0));
    return ptr >= base + EE_REG(s, ee, cntxt + CNTXT_LENGTH) ? base : ptr;
}

static void gpi_event(QcomGpiState *s, unsigned ee, const uint32_t *event,
                      bool irq)
{
    uint64_t rp = ee_reg64(s, ee, EE_EV_CNTXT + CNTXT_RP);
    uint32_t buf[4];

    trace_qcom_gpi_event(ee, event[0], event[1], event[2], event[3]);
    if (gpi_state(s, ee, EE_EV_CNTXT) != STATE_ALLOCATED ||
        rp == ee_reg64(s, ee, EE_EV_CNTXT + CNTXT_WP)) {
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: GPII %u has no room for an event\n",
                      DEVICE(s)->canonical_path, ee);
        EE_REG(s, ee, EE_GLOB_IRQ) |= GLOB_ERROR;
        return;
    }
    for (int i = 0; i < ARRAY_SIZE(buf); i++) {
        buf[i] = cpu_to_le32(event[i]);
    }
    dma_memory_write(&s->dma_as, rp, buf, sizeof(buf),
                     MEMTXATTRS_UNSPECIFIED);
    ee_set_reg64(s, ee, EE_EV_CNTXT + CNTXT_RP,
                 gpi_ring_next(s, ee, EE_EV_CNTXT, rp));
    if (irq) {
        EE_REG(s, ee, EE_IEOB_IRQ) |= 1;
    }
}

static void gpi_complete_event(QcomGpiState *s, unsigned ee, unsigned ch,
                               uint64_t ptr, uint32_t flags, uint32_t len,
                               uint8_t code)
{
    uint32_t event[4] = {
        ptr, ptr >> 32, (len & 0xffffff) | (uint32_t)code << 24,
        EV_XFER_COMPLETE << 16 | ch << 24,
    };

    gpi_event(s, ee, event, !(flags & TRE_BEI));
}

/* Report an element which is done, if it asks for it */
static void gpi_complete(QcomGpiState *s, unsigned ee, unsigned ch,
                         uint64_t ptr, uint32_t flags, uint32_t len)
{
    if ((flags & TRE_IEOT) && !(flags & TRE_CHAIN)) {
        gpi_complete_event(s, ee, ch, ptr, flags, len, EV_CODE_EOT);
    } else if (flags & TRE_IEOB) {
        gpi_complete_event(s, ee, ch, ptr, flags, len, EV_CODE_EOB);
    }
}

/* A serial engine reports an error: the channels stop */
static void gpi_notify(QcomGpiState *s, unsigned ee, unsigned ch,
                       uint32_t status, uint32_t count)
{
    uint32_t event[4] = {
        status, 0, count & 0xffffff, EV_QUP_NOTIFY << 16 | ch << 24,
    };

    gpi_event(s, ee, event, true);
    gpi_set_state(s, ee, ch_cntxt(CH_TX), STATE_STOPPED);
    gpi_set_state(s, ee, ch_cntxt(CH_RX), STATE_STOPPED);
}

static void gpi_ring_error(QcomGpiState *s, unsigned ee, unsigned ch,
                           uint64_t ptr)
{
    qemu_log_mask(LOG_GUEST_ERROR,
                  "%s: bad transfer ring element at 0x%" PRIx64
                  " of GPII %u channel %u\n",
                  DEVICE(s)->canonical_path, ptr, ee, ch);
    gpi_complete_event(s, ee, ch, ptr, 0, 0, EV_CODE_ERROR);
    gpi_set_state(s, ee, ch_cntxt(ch), STATE_ERROR);
}

/* Get the element at *ptr and advance that, unless the ring ends here */
static bool gpi_fetch(QcomGpiState *s, unsigned ee, unsigned ch,
                      uint64_t *ptr, uint32_t *tre)
{
    hwaddr cntxt = ch_cntxt(ch);

    if (gpi_state(s, ee, cntxt) != STATE_STARTED ||
        *ptr == ee_reg64(s, ee, cntxt + CNTXT_WP)) {
        return false;
    }
    if (dma_memory_read(&s->dma_as, *ptr, tre, TRE_SIZE,
                        MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
        gpi_ring_error(s, ee, ch, *ptr);
        return false;
    }
    for (int i = 0; i < TRE_SIZE / 4; i++) {
        tre[i] = le32_to_cpu(tre[i]);
    }
    trace_qcom_gpi_tre(ee, ch, *ptr, tre[0], tre[1], tre[2], tre[3]);
    *ptr = gpi_ring_next(s, ee, cntxt, *ptr);
    return true;
}

/*
 * Collect the buffers of a chain of elements, beginning with @tre, which was
 * at @ptr. @next is the position after it. Copies the data to or from @buf if
 * that isn't NULL, and completes the elements if @done is set.
 *
 * Returns the number of bytes, or -1 if the chain isn't complete yet or broken.
 */
static int64_t gpi_data(QcomGpiState *s, unsigned ee, unsigned ch,
                        uint64_t ptr, uint64_t *next, const uint32_t *first,
                        uint8_t *buf, uint32_t limit, bool done)
{
    uint32_t tre[TRE_SIZE / 4];
    uint32_t pos = 0;

    memcpy(tre, first, sizeof(tre));
    for (;;) {
        bool immediate = TRE_TYPE(tre[3]) == TYPE_IMMEDIATE_DMA;
        uint32_t len = immediate ? TRE_IMMEDIATE_LEN(tre[2]) : TRE_LEN(tre[2]);
        uint64_t addr = (uint64_t)tre[1] << 32 | tre[0];
        uint32_t n;

        if ((!immediate && TRE_TYPE(tre[3]) != TYPE_DMA) ||
            (immediate && (len > 8 || ch == CH_RX)) ||
            pos + len > MAX_TRANSFER) {
            gpi_ring_error(s, ee, ch, ptr);
            return -1;
        }
        n = buf ? MIN(len, limit - MIN(limit, pos)) : 0;
        if (n && immediate) {
            uint32_t data[2] = { cpu_to_le32(tre[0]), cpu_to_le32(tre[1]) };

            memcpy(buf + pos, data, n);
        } else if (n && dma_memory_rw(&s->dma_as, addr, buf + pos, n,
                                      ch == CH_RX ? DMA_DIRECTION_FROM_DEVICE
                                                  : DMA_DIRECTION_TO_DEVICE,
                                      MEMTXATTRS_UNSPECIFIED) != MEMTX_OK) {
            gpi_ring_error(s, ee, ch, ptr);
            return -1;
        }
        pos += len;
        if (done) {
            gpi_complete(s, ee, ch, ptr, tre[3], n);
        }
        if (!(tre[3] & TRE_CHAIN)) {
            return pos;
        }
        ptr = *next;
        if (!gpi_fetch(s, ee, ch, next, tre)) {
            return -1;
        }
    }
}

/*
 * Run the command in @go, with the elements for its data after it. Returns
 * false if not all of these are there yet.
 */
static bool gpi_go(QcomGpiState *s, unsigned ee, const uint32_t *go,
                   uint64_t *tx_next)
{
    uint32_t scratch = EE_REG(s, ee, ch_cntxt(CH_TX) + CNTXT_SCRATCH_0);
    QcomGeniSeState *se = s->se[SCRATCH_SE(scratch)];
    uint32_t rx_len = TRE_LEN(go[2]);
    g_autofree uint8_t *tx = NULL;
    g_autofree uint8_t *rx = NULL;
    uint32_t tx_tre[TRE_SIZE / 4], rx_tre[TRE_SIZE / 4];
    uint64_t tx_ptr = *tx_next, tx_start = 0;
    uint64_t rx_ptr = ee_reg64(s, ee, ch_cntxt(CH_RX) + CNTXT_RP);
    uint64_t rx_start = rx_ptr, rx_next = rx_ptr;
    int64_t tx_len = 0;
    uint32_t status, count = 0;
    bool receive;

    if (!se) {
        gpi_ring_error(s, ee, CH_TX, *tx_next);
        return false;
    }

    /* Commands: 1 sends, 2 receives and 3 (SPI) does both */
    receive = GO_CMD(go[0]) == 2 || GO_CMD(go[0]) == 3;

    if (go[3] & TRE_CHAIN) {
        tx_start = tx_ptr;
        if (!gpi_fetch(s, ee, CH_TX, &tx_ptr, tx_tre)) {
            return false;
        }
        *tx_next = tx_ptr;
        tx_len = gpi_data(s, ee, CH_TX, tx_start, tx_next, tx_tre, NULL, 0,
                          false);
        if (tx_len < 0) {
            return false;
        }
        tx = g_malloc0(tx_len);
        *tx_next = tx_ptr;
        if (gpi_data(s, ee, CH_TX, tx_start, tx_next, tx_tre, tx, tx_len,
                     false) < 0) {
            return false;
        }
    }
    if (receive && rx_len) {
        if (!gpi_fetch(s, ee, CH_RX, &rx_ptr, rx_tre)) {
            return false;
        }
        rx_next = rx_ptr;
        if (gpi_data(s, ee, CH_RX, rx_start, &rx_next, rx_tre, NULL, 0,
                     false) < 0) {
            return false;
        }
        rx = g_malloc0(rx_len);
    }

    switch (SCRATCH_PROTO(scratch)) {
    case PROTO_I2C:
        status = qcom_geni_se_gsi_i2c(se, GO_I2C_ADDR(go[0]), tx, tx_len, rx,
                                      receive ? rx_len : 0,
                                      GO_I2C_STRETCH(go[0]), &count);
        break;
    case PROTO_SPI:
        status = qcom_geni_se_gsi_spi(se, tx, tx_len, rx,
                                      receive ? rx_len : 0);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: protocol %u\n",
                      DEVICE(s)->canonical_path, SCRATCH_PROTO(scratch));
        gpi_ring_error(s, ee, CH_TX, *tx_next);
        return false;
    }

    if (status) {
        gpi_notify(s, ee, CH_TX, status, count);
        return true;
    }
    if (tx) {
        *tx_next = tx_ptr;
        gpi_data(s, ee, CH_TX, tx_start, tx_next, tx_tre, tx, tx_len,
                 true);
    }
    if (rx) {
        rx_next = rx_ptr;
        gpi_data(s, ee, CH_RX, rx_start, &rx_next, rx_tre, rx, rx_len, true);
        ee_set_reg64(s, ee, ch_cntxt(CH_RX) + CNTXT_RP, rx_next);
    }
    return true;
}

/* Run what is in the rings of an interface */
static void gpi_run(QcomGpiState *s, unsigned ee)
{
    hwaddr cntxt = ch_cntxt(CH_TX);

    while (gpi_state(s, ee, cntxt) == STATE_STARTED) {
        uint64_t ptr = ee_reg64(s, ee, cntxt + CNTXT_RP);
        uint64_t next = ptr;
        uint32_t tre[TRE_SIZE / 4];

        if (!gpi_fetch(s, ee, CH_TX, &next, tre)) {
            break;
        }
        switch (TRE_TYPE(tre[3])) {
        case TYPE_GO:
            if (!gpi_go(s, ee, tre, &next)) {
                goto out;
            }
            if (gpi_state(s, ee, cntxt) != STATE_STARTED) {
                break;
            }
            gpi_complete(s, ee, CH_TX, ptr, tre[3] & ~TRE_IEOT, 0);
            break;
        case TYPE_CONFIG0:      /* clock and word size */
        case TYPE_LOCK:         /* of the engine for this interface */
        case TYPE_UNLOCK:
            gpi_complete(s, ee, CH_TX, ptr, tre[3], 0);
            break;
        default:
            gpi_ring_error(s, ee, CH_TX, ptr);
            goto out;
        }
        ee_set_reg64(s, ee, cntxt + CNTXT_RP, next);
    }
out:
    gpi_update_irq(s, ee);
}

static void gpi_channel_command(QcomGpiState *s, unsigned ee, uint32_t value)
{
    unsigned ch = CMD_CH(value);
    hwaddr cntxt = ch_cntxt(ch);

    trace_qcom_gpi_command(ee, "channel", ch, CMD_OP(value));
    if (!gpi_running(s) || ch >= NUM_CHANNELS) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: command 0x%08x for GPII %u\n",
                      DEVICE(s)->canonical_path, value, ee);
        return;
    }
    switch (CMD_OP(value)) {
    case CMD_ALLOCATE:
        gpi_set_state(s, ee, cntxt, STATE_ALLOCATED);
        break;
    case CMD_START:
        if (gpi_state(s, ee, cntxt) == STATE_ALLOCATED) {
            uint64_t base = ee_reg64(s, ee, cntxt + CNTXT_BASE);

            ee_set_reg64(s, ee, cntxt + CNTXT_RP, base);
            ee_set_reg64(s, ee, cntxt + CNTXT_WP, base);
        }
        gpi_set_state(s, ee, cntxt, STATE_STARTED);
        gpi_run(s, ee);
        break;
    case CMD_STOP:
        gpi_set_state(s, ee, cntxt, STATE_STOPPED);
        break;
    case CMD_RESET:
        gpi_set_state(s, ee, cntxt, STATE_ALLOCATED);
        break;
    case CMD_DE_ALLOC:
        gpi_set_state(s, ee, cntxt, STATE_NOT_ALLOCATED);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: channel command %u\n",
                      DEVICE(s)->canonical_path, CMD_OP(value));
        break;
    }
    EE_REG(s, ee, EE_CH_IRQ) |= BIT(ch);
}

static void gpi_event_command(QcomGpiState *s, unsigned ee, uint32_t value)
{
    trace_qcom_gpi_command(ee, "event", CMD_CH(value), CMD_OP(value));
    if (!gpi_running(s) || CMD_CH(value)) {
        qemu_log_mask(LOG_GUEST_ERROR, "%s: event command 0x%08x for GPII %u\n",
                      DEVICE(s)->canonical_path, value, ee);
        return;
    }
    switch (CMD_OP(value)) {
    case CMD_ALLOCATE:
    case CMD_RESET:
        gpi_set_state(s, ee, EE_EV_CNTXT, STATE_ALLOCATED);
        break;
    case CMD_DE_ALLOC:
        gpi_set_state(s, ee, EE_EV_CNTXT, STATE_NOT_ALLOCATED);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: event ring command %u\n",
                      DEVICE(s)->canonical_path, CMD_OP(value));
        break;
    }
    EE_REG(s, ee, EE_EV_IRQ) |= 1;
}

static void gpi_ee_write(QcomGpiState *s, unsigned ee, hwaddr offset,
                         uint32_t value)
{
    uint32_t *reg = &EE_REG(s, ee, offset);

    switch (offset) {
    case EE_CH_CNTXT ... EE_CH_CNTXT + 0x80 * NUM_CHANNELS - 1:
    case EE_EV_CNTXT ... EE_EV_CNTXT + 0x7f:
        switch (offset & 0x7f) {
        case CNTXT_0:
            *reg = deposit32(value, CNTXT_0_STATE_SHIFT, CNTXT_0_STATE_LEN,
                             extract32(*reg, CNTXT_0_STATE_SHIFT,
                                       CNTXT_0_STATE_LEN));
            return;
        case CNTXT_BASE:
        case CNTXT_BASE + 4:
            *reg = value;
            if (offset >= EE_EV_CNTXT) {
                /* Nothing starts an event ring, so do this now */
                ee_set_reg64(s, ee, EE_EV_CNTXT + CNTXT_RP,
                             ee_reg64(s, ee, EE_EV_CNTXT + CNTXT_BASE));
            }
            return;
        case CNTXT_RP ... CNTXT_WP + 7:
            return;
        }
        *reg = value;
        return;
    case EE_CH_DOORBELL ... EE_CH_DOORBELL + 8 * NUM_CHANNELS - 1:
        *reg = value;
        if (!(offset & 4)) {
            unsigned ch = (offset - EE_CH_DOORBELL) / 8;

            ee_set_reg64(s, ee, ch_cntxt(ch) + CNTXT_WP,
                         ee_reg64(s, ee, offset));
            gpi_run(s, ee);
        }
        return;
    case EE_EV_DOORBELL:
        *reg = value;
        ee_set_reg64(s, ee, EE_EV_CNTXT + CNTXT_WP, ee_reg64(s, ee, offset));
        return;
    case EE_CH_CMD:
        gpi_channel_command(s, ee, value);
        return;
    case EE_EV_CMD:
        gpi_event_command(s, ee, value);
        return;
    case EE_GENERIC_CMD:
        trace_qcom_gpi_command(ee, "generic", 0, value);
        if (gpi_running(s)) {
            EE_REG(s, ee, EE_SCRATCH_0) = GENERIC_CMD_SUCCESS;
            EE_REG(s, ee, EE_GLOB_IRQ) |= GLOB_GP_INT1;
        }
        return;
    case EE_CH_IRQ_CLR:
        EE_REG(s, ee, EE_CH_IRQ) &= ~value;
        return;
    case EE_EV_IRQ_CLR:
        EE_REG(s, ee, EE_EV_IRQ) &= ~value;
        return;
    case EE_IEOB_IRQ_CLR:
        EE_REG(s, ee, EE_IEOB_IRQ) &= ~value;
        return;
    case EE_GLOB_IRQ_CLR:
        EE_REG(s, ee, EE_GLOB_IRQ) &= ~value;
        return;
    case EE_GSI_IRQ_CLR:
        EE_REG(s, ee, EE_GSI_IRQ) &= ~value;
        return;
    case EE_STATUS:
    case EE_TYPE_IRQ:
    case EE_CH_IRQ:
    case EE_EV_IRQ:
    case EE_IEOB_IRQ:
    case EE_GLOB_IRQ:
    case EE_GSI_IRQ:
        return;
    }
    *reg = value;
}

static bool gpi_is_ee(hwaddr offset, unsigned *ee, hwaddr *reg)
{
    if (offset < EE_BASE || offset >= EE_BASE + QCOM_GPI_INTERFACES * EE_SIZE) {
        return false;
    }
    *ee = (offset - EE_BASE) / EE_SIZE;
    *reg = (offset - EE_BASE) % EE_SIZE;
    return true;
}

static uint64_t gpi_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomGpiState *s = opaque;
    uint32_t value = s->regs[offset / 4];
    unsigned ee;
    hwaddr reg;

    if (gpi_is_ee(offset, &ee, &reg) && reg == EE_STATUS) {
        value = gpi_running(s) ? STATUS_ENABLED : 0;
    }
    trace_qcom_gpi_read(offset, value);
    return value;
}

static void gpi_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomGpiState *s = opaque;
    unsigned ee;
    hwaddr reg;

    if (offset < GSI_INST_RAM) {
        trace_qcom_gpi_write(offset, value);
    }
    if (gpi_is_ee(offset, &ee, &reg)) {
        gpi_ee_write(s, ee, reg, value);
        gpi_update_irq(s, ee);
    } else {
        s->regs[offset / 4] = value;
    }
}

static const MemoryRegionOps gpi_ops = {
    .read = gpi_read,
    .write = gpi_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 8 },
};

static void gpi_reset(DeviceState *dev)
{
    QcomGpiState *s = QCOM_GPI(dev);

    memset(s->regs, 0, sizeof(s->regs));
}

static void gpi_realize(DeviceState *dev, Error **errp)
{
    QcomGpiState *s = QCOM_GPI(dev);

    if (!s->dma) {
        error_setg(errp, "dma property was not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma, "qcom-gpi");
}

static void gpi_init(Object *obj)
{
    QcomGpiState *s = QCOM_GPI(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &gpi_ops, s, TYPE_QCOM_GPI,
                          QCOM_GPI_MMIO_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    for (int i = 0; i < QCOM_GPI_INTERFACES; i++) {
        sysbus_init_irq(sbd, &s->irq[i]);
    }
    for (int i = 0; i < QCOM_GPI_MAX_SE; i++) {
        g_autofree char *name = g_strdup_printf("se[%d]", i);

        object_property_add_link(obj, name, TYPE_QCOM_GENI_SE,
                                 (Object **)&s->se[i],
                                 qdev_prop_allow_set_link_before_realize,
                                 OBJ_PROP_LINK_STRONG);
    }
}

static const VMStateDescription vmstate_gpi = {
    .name = TYPE_QCOM_GPI,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomGpiState, QCOM_GPI_MMIO_SIZE / 4),
        VMSTATE_END_OF_LIST()
    },
};

static const Property gpi_properties[] = {
    DEFINE_PROP_LINK("dma", QcomGpiState, dma, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void gpi_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm GPI DMA controller";
    dc->realize = gpi_realize;
    dc->vmsd = &vmstate_gpi;
    device_class_set_legacy_reset(dc, gpi_reset);
    device_class_set_props(dc, gpi_properties);
}

static const TypeInfo gpi_types[] = {
    {
        .name = TYPE_QCOM_GPI,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomGpiState),
        .instance_init = gpi_init,
        .class_init = gpi_class_init,
    },
};
DEFINE_TYPES(gpi_types)
