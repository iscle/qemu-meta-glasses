/*
 * Qualcomm QUPv3 GENI (generic interface) serial engine
 *
 * The engine has a main sequencer which runs transmit commands and all I2C
 * commands, and a secondary one which runs UART reception. Data passes
 * through word wide FIFOs or through the engine's own DMA.
 *
 * Transfers complete as soon as their data is available: baud rates are not
 * modelled. The only words which SPI supports are bytes.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qapi/error.h"
#include "hw/char/qcom_geni_se.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties-system.h"
#include "migration/vmstate.h"
#include "system/dma.h"
#include "trace.h"

#define GENI_INIT_CFG_REVISION  0x000
#define GENI_S_INIT_CFG_REVISION 0x004
#define GENI_OUTPUT_CTRL        0x024
#define GENI_STATUS             0x040
#define   STATUS_M_ACTIVE       BIT(0)
#define   STATUS_S_ACTIVE       BIT(12)
#define GENI_CLK_CTRL_RO        0x060
#define GENI_IF_DISABLE_RO      0x064
#define GENI_FW_REVISION_RO     0x068
#define GENI_S_FW_REVISION_RO   0x06c
#define GENI_DMA_MODE_EN        0x258
#define GENI_TX_PACKING_CFG0    0x260
#define GENI_TX_PACKING_CFG1    0x264
#define SPI_WORD_LEN            0x268   /* minus 4 */
#define SPI_TX_TRANS_LEN        0x26c
#define SPI_RX_TRANS_LEN        0x270
#define UART_TX_TRANS_LEN       0x270
#define I2C_TX_TRANS_LEN        0x26c
#define I2C_RX_TRANS_LEN        0x270
#define GENI_M_CMD0             0x600
#define GENI_M_CMD_CTRL         0x604
#define   CMD_CANCEL            BIT(2)
#define   CMD_ABORT             BIT(1)
#define   CMD_DISABLE           BIT(0)
#define GENI_M_IRQ_STATUS       0x610
#define   IRQ_CMD_DONE          BIT(0)
#define   IRQ_ILLEGAL_CMD       BIT(2)
#define   IRQ_CMD_FAILURE       BIT(3)
#define   IRQ_CMD_CANCEL        BIT(4)
#define   IRQ_CMD_ABORT         BIT(5)
#define   M_IRQ_GP1             BIT(10)
#define   S_IRQ_GP2             BIT(11)
#define   S_IRQ_GP3             BIT(12)
#define   IRQ_RX_WATERMARK      BIT(26)
#define   IRQ_RX_LAST           BIT(27)
#define   M_IRQ_TX_WR_ERR       BIT(29)
#define   M_IRQ_TX_WATERMARK    BIT(30)
#define   M_IRQ_SEC             BIT(31)
#define GENI_M_IRQ_EN           0x614
#define GENI_M_IRQ_CLEAR        0x618
#define GENI_M_IRQ_EN_SET       0x61c
#define GENI_M_IRQ_EN_CLEAR     0x620
#define GENI_S_CMD0             0x630
#define GENI_S_CMD_CTRL         0x634
#define GENI_S_IRQ_STATUS       0x640
#define GENI_S_IRQ_EN           0x644
#define GENI_S_IRQ_CLEAR        0x648
#define GENI_S_IRQ_EN_SET       0x64c
#define GENI_S_IRQ_EN_CLEAR     0x650
#define GENI_TX_FIFO            0x700   /* 16 words, all the same port */
#define GENI_RX_FIFO            0x780
#define GENI_TX_FIFO_STATUS     0x800
#define GENI_RX_FIFO_STATUS     0x804
#define   RX_LAST               BIT(31)
#define   RX_LAST_BYTES_SHIFT   28
#define GENI_TX_WATERMARK       0x80c
#define GENI_RX_WATERMARK       0x810
#define GENI_IOS                0x908
#define GENI_M_GP_LENGTH        0x910
#define DMA_TX_PTR_L            0xc30
#define DMA_TX_PTR_H            0xc34
#define DMA_TX_LEN              0xc3c
#define DMA_TX_IRQ_STAT         0xc40
#define   DMA_DONE              BIT(0)
#define   DMA_EOT               BIT(1)
#define   DMA_AHB_ERR           BIT(2)
#define   DMA_RESET_DONE        BIT(3)
#define   DMA_FLUSH_DONE        BIT(4)
#define DMA_TX_IRQ_CLR          0xc44
#define DMA_TX_IRQ_EN           0xc48
#define DMA_TX_IRQ_EN_SET       0xc4c
#define DMA_TX_IRQ_EN_CLR       0xc50
#define DMA_TX_LEN_IN           0xc54
#define DMA_TX_FSM_RST          0xc58
#define DMA_RX_PTR_L            0xd30
#define DMA_RX_PTR_H            0xd34
#define DMA_RX_LEN              0xd3c
#define DMA_RX_IRQ_STAT         0xd40
#define DMA_RX_IRQ_CLR          0xd44
#define DMA_RX_IRQ_EN           0xd48
#define DMA_RX_IRQ_EN_SET       0xd4c
#define DMA_RX_IRQ_EN_CLR       0xd50
#define DMA_RX_LEN_IN           0xd54
#define DMA_RX_FSM_RST          0xd58
#define DMA_RX_FLUSH            0xd60
#define SE_IRQ_EN               0xe1c
#define   SE_IRQ_DMA_RX         BIT(0)
#define   SE_IRQ_DMA_TX         BIT(1)
#define   SE_IRQ_GENI_M         BIT(2)
#define   SE_IRQ_GENI_S         BIT(3)
#define DMA_IF_EN_RO            0xe20
#define SE_HW_PARAM_0           0xe24
#define SE_HW_PARAM_1           0xe28
#define GENI_FW_REVISION        0x1000
#define GENI_S_FW_REVISION      0x1004
#define GENI_CLK_CTRL           0x2000
#define DMA_IF_EN               0x2004
#define FIFO_IF_DISABLE         0x2008

/* Serial protocols, from the firmware revision register */
#define PROTO_SPI               1
#define PROTO_UART              2
#define PROTO_I2C               3

#define UART_START              1

/* Bits: transmit and receive. Both together are full duplex. */
#define SPI_OP_TX               1
#define SPI_OP_RX               2
#define SPI_OP_FULL_DUPLEX      3

#define I2C_OP_WRITE            1
#define I2C_OP_READ             2
#define I2C_OP_WRITE_READ       3
#define I2C_OP_ADDR_ONLY        4
#define I2C_OP_BUS_CLEAR        6
#define I2C_OP_STOP             7
#define I2C_STOP_STRETCH        BIT(2)

#define REG(s, off)             ((s)->regs[(off) / 4])

static unsigned geni_proto(QcomGeniSeState *s)
{
    return extract32(REG(s, GENI_FW_REVISION), 8, 8);
}

static unsigned geni_rx_words(QcomGeniSeState *s)
{
    return DIV_ROUND_UP(s->rx_len, 4);
}

/* The FIFO watermark conditions are levels which the status latches */
static void geni_update(QcomGeniSeState *s)
{
    uint32_t sec = 0;
    bool level = false;

    if (s->tx_words < (REG(s, GENI_TX_WATERMARK) & 0x3f) &&
        !REG(s, GENI_DMA_MODE_EN)) {
        REG(s, GENI_M_IRQ_STATUS) |= M_IRQ_TX_WATERMARK;
    }
    if (geni_rx_words(s) && !REG(s, GENI_DMA_MODE_EN)) {
        if (geni_proto(s) == PROTO_UART) {
            /* The stale timer closes the burst at once: always the last */
            REG(s, GENI_S_IRQ_STATUS) |= IRQ_RX_LAST;
        } else {
            REG(s, GENI_M_IRQ_STATUS) |= s->rx_left ? IRQ_RX_WATERMARK
                                                    : IRQ_RX_LAST;
        }
    }

    sec = REG(s, GENI_S_IRQ_STATUS) & REG(s, GENI_S_IRQ_EN);
    if (sec) {
        REG(s, GENI_M_IRQ_STATUS) |= M_IRQ_SEC;
    } else {
        REG(s, GENI_M_IRQ_STATUS) &= ~M_IRQ_SEC;
    }

    if (REG(s, SE_IRQ_EN) & SE_IRQ_GENI_M) {
        level |= REG(s, GENI_M_IRQ_STATUS) & REG(s, GENI_M_IRQ_EN);
    }
    if (REG(s, SE_IRQ_EN) & SE_IRQ_GENI_S) {
        level |= sec;
    }
    if (REG(s, SE_IRQ_EN) & SE_IRQ_DMA_TX) {
        level |= REG(s, DMA_TX_IRQ_STAT) & REG(s, DMA_TX_IRQ_EN);
    }
    if (REG(s, SE_IRQ_EN) & SE_IRQ_DMA_RX) {
        level |= REG(s, DMA_RX_IRQ_STAT) & REG(s, DMA_RX_IRQ_EN);
    }
    qemu_set_irq(s->irq, level);
}

static void geni_m_done(QcomGeniSeState *s, uint32_t irqs)
{
    s->m_active = false;
    s->tx_left = 0;
    s->rx_left = 0;
    REG(s, GENI_M_IRQ_STATUS) |= irqs;
}

/*
 * Extract the next symbols from a transmit FIFO word. The packing registers
 * hold four vectors, each describing one symbol: its first bit, direction,
 * length and whether it is the last one of the word.
 */
static unsigned geni_unpack(QcomGeniSeState *s, uint32_t word, uint8_t *out)
{
    /* The order of the bits on the wire */
    bool msb_first = geni_proto(s) != PROTO_UART;
    unsigned n;

    for (n = 0; n < 4; n++) {
        uint32_t cfg = REG(s, n < 2 ? GENI_TX_PACKING_CFG0
                                    : GENI_TX_PACKING_CFG1);
        uint32_t vec = extract32(cfg, (n & 1) * 10, 10);
        unsigned start = extract32(vec, 5, 5);
        bool descending = extract32(vec, 4, 1);
        unsigned len = extract32(vec, 1, 3) + 1;
        uint8_t val = 0;

        for (unsigned i = 0; i < len; i++) {
            unsigned bit = (descending ? start - i : start + i) & 31;

            val |= extract32(word, bit, 1) << (msb_first ? len - 1 - i : i);
        }
        out[n] = val;
        if (vec & 1) {
            return n + 1;
        }
    }
    return n;
}

static bool geni_send(QcomGeniSeState *s, const uint8_t *buf, unsigned len)
{
    if (geni_proto(s) == PROTO_I2C) {
        for (unsigned i = 0; i < len; i++) {
            if (i2c_send(s->i2c, buf[i])) {
                s->i2c_nack = true;
                return false;
            }
        }
    } else {
        qemu_chr_fe_write_all(&s->chr, buf, len);
    }
    return true;
}

static void geni_i2c_finish(QcomGeniSeState *s)
{
    uint32_t param = REG(s, GENI_M_CMD0);

    if (s->i2c_nack) {
        i2c_end_transfer(s->i2c);
        geni_m_done(s, IRQ_CMD_FAILURE | M_IRQ_GP1 | IRQ_CMD_DONE);
        return;
    }
    if (!(param & I2C_STOP_STRETCH)) {
        i2c_end_transfer(s->i2c);
    }
    geni_m_done(s, IRQ_CMD_DONE);
}

/* Move words from the transmit FIFO to the wire, except for SPI */
static void geni_run_tx(QcomGeniSeState *s)
{
    unsigned used = 0;

    if (geni_proto(s) == PROTO_SPI) {
        return;
    }
    while (s->m_active && s->tx_left && used < s->tx_words) {
        uint8_t buf[4];
        unsigned n = MIN(geni_unpack(s, s->tx_fifo[used++], buf), s->tx_left);

        s->tx_left -= n;
        if (!geni_send(s, buf, n)) {
            s->tx_left = 0;
        }
        if (!s->tx_left) {
            if (geni_proto(s) == PROTO_I2C) {
                if (!s->rx_left) {
                    geni_i2c_finish(s);
                }
            } else {
                geni_m_done(s, IRQ_CMD_DONE);
            }
        }
    }
    s->tx_words -= used;
    memmove(s->tx_fifo, s->tx_fifo + used, s->tx_words * 4);
}

static void geni_i2c_fill_rx(QcomGeniSeState *s)
{
    if (geni_proto(s) != PROTO_I2C || !s->m_active || s->tx_left ||
        !s->rx_left || REG(s, GENI_DMA_MODE_EN)) {
        return;
    }
    while (s->rx_left && s->rx_len < sizeof(s->rx_fifo)) {
        s->rx_fifo[s->rx_len++] = i2c_recv(s->i2c);
        s->rx_left--;
    }
    if (!s->rx_left) {
        geni_i2c_finish(s);
    }
}

static void geni_i2c_command(QcomGeniSeState *s, unsigned op, uint32_t param)
{
    uint8_t addr = extract32(param, 9, 7);
    bool recv = op == I2C_OP_READ;

    s->i2c_nack = false;
    switch (op) {
    case I2C_OP_WRITE:
    case I2C_OP_READ:
    case I2C_OP_WRITE_READ:
    case I2C_OP_ADDR_ONLY:
        s->i2c_nack = i2c_start_transfer(s->i2c, addr, recv);
        trace_qcom_geni_i2c(DEVICE(s)->canonical_path, addr, recv,
                            s->i2c_nack);
        if (s->i2c_nack) {
            geni_i2c_finish(s);
            break;
        }
        s->tx_left = recv || op == I2C_OP_ADDR_ONLY ? 0
                                                    : REG(s, I2C_TX_TRANS_LEN);
        s->rx_left = recv ? REG(s, I2C_RX_TRANS_LEN) : 0;
        if (!s->tx_left && !s->rx_left) {
            geni_i2c_finish(s);
        }
        break;
    case I2C_OP_STOP:
    case I2C_OP_BUS_CLEAR:
        i2c_end_transfer(s->i2c);
        geni_m_done(s, IRQ_CMD_DONE);
        break;
    default:
        geni_m_done(s, IRQ_ILLEGAL_CMD);
        break;
    }
}

static void geni_spi_command(QcomGeniSeState *s, unsigned op)
{
    if (op < SPI_OP_TX || op > SPI_OP_FULL_DUPLEX ||
        (REG(s, SPI_WORD_LEN) & 0x3ff) + 4 != 8) {
        qemu_log_mask(LOG_UNIMP, "%s: SPI command %u for words of %u bits\n",
                      DEVICE(s)->canonical_path, op,
                      (REG(s, SPI_WORD_LEN) & 0x3ff) + 4);
        geni_m_done(s, IRQ_ILLEGAL_CMD);
        return;
    }
    s->tx_left = op & SPI_OP_TX ? REG(s, SPI_TX_TRANS_LEN) & 0xffffff : 0;
    s->rx_left = op & SPI_OP_RX ? REG(s, SPI_RX_TRANS_LEN) & 0xffffff : 0;
    if (!s->tx_left && !s->rx_left) {
        geni_m_done(s, IRQ_CMD_DONE);
    }
}

/* Transfer as much as both FIFOs allow */
static void geni_spi_run(QcomGeniSeState *s)
{
    unsigned used = 0;

    if (geni_proto(s) != PROTO_SPI || REG(s, GENI_DMA_MODE_EN)) {
        return;
    }
    while (s->m_active &&
           (!s->rx_left || s->rx_len + 4 <= sizeof(s->rx_fifo))) {
        uint8_t buf[4] = { 0 };
        unsigned n = 4;

        if (s->tx_left) {
            if (used == s->tx_words) {
                break;
            }
            n = geni_unpack(s, s->tx_fifo[used++], buf);
        }
        for (unsigned i = 0; i < n && (s->tx_left || s->rx_left); i++) {
            uint8_t in = ssi_transfer(s->spi, buf[i]);

            s->tx_left -= !!s->tx_left;
            if (s->rx_left) {
                s->rx_left--;
                s->rx_fifo[s->rx_len++] = in;
            }
        }
        if (!s->tx_left && !s->rx_left) {
            geni_m_done(s, IRQ_CMD_DONE);
        }
    }
    s->tx_words -= used;
    memmove(s->tx_fifo, s->tx_fifo + used, s->tx_words * 4);
}

static void geni_run_fifo(QcomGeniSeState *s)
{
    geni_run_tx(s);
    geni_i2c_fill_rx(s);
    geni_spi_run(s);
}

static void geni_m_command(QcomGeniSeState *s, uint32_t value)
{
    unsigned op = extract32(value, 27, 5);

    trace_qcom_geni_command(DEVICE(s)->canonical_path, geni_proto(s), value);
    s->m_active = true;
    switch (geni_proto(s)) {
    case PROTO_UART:
        s->tx_left = REG(s, UART_TX_TRANS_LEN);
        if (op != UART_START) {
            /* The other primitives drive a break or the flow control lines */
            geni_m_done(s, IRQ_CMD_DONE);
        } else if (!s->tx_left) {
            geni_m_done(s, IRQ_CMD_DONE);
        }
        break;
    case PROTO_I2C:
        geni_i2c_command(s, op, value);
        break;
    case PROTO_SPI:
        geni_spi_command(s, op);
        break;
    default:
        qemu_log_mask(LOG_UNIMP, "%s: command 0x%x for protocol %u\n",
                      DEVICE(s)->canonical_path, value, geni_proto(s));
        geni_m_done(s, IRQ_ILLEGAL_CMD);
        break;
    }
    if (!REG(s, GENI_DMA_MODE_EN)) {
        geni_run_fifo(s);
    }
}

static void geni_dma_spi(QcomGeniSeState *s);

static void geni_dma_tx(QcomGeniSeState *s, uint32_t len)
{
    dma_addr_t addr = deposit64(REG(s, DMA_TX_PTR_L), 32, 32,
                                REG(s, DMA_TX_PTR_H));
    uint32_t irqs = DMA_DONE | DMA_EOT;
    uint32_t done = 0;

    if (geni_proto(s) == PROTO_SPI) {
        geni_dma_spi(s);
        return;
    }
    while (done < len && s->m_active) {
        uint8_t buf[256];
        unsigned n = MIN(sizeof(buf), len - done);

        if (dma_memory_read(&s->dma_as, addr + done, buf, n,
                            MEMTXATTRS_UNSPECIFIED)) {
            irqs = DMA_AHB_ERR;
            break;
        }
        if (!geni_send(s, buf, n)) {
            break;
        }
        done += n;
    }
    REG(s, DMA_TX_LEN_IN) = done;
    REG(s, DMA_TX_IRQ_STAT) |= irqs;
    if (s->m_active) {
        if (geni_proto(s) == PROTO_I2C) {
            geni_i2c_finish(s);
        } else {
            geni_m_done(s, IRQ_CMD_DONE);
        }
    }
}

static void geni_dma_rx_data(QcomGeniSeState *s, const uint8_t *buf,
                             uint32_t len)
{
    dma_addr_t addr = deposit64(REG(s, DMA_RX_PTR_L), 32, 32,
                                REG(s, DMA_RX_PTR_H));
    uint32_t irqs = DMA_DONE | DMA_EOT;

    if (dma_memory_write(&s->dma_as, addr, buf, len,
                         MEMTXATTRS_UNSPECIFIED)) {
        irqs = DMA_AHB_ERR;
    }
    REG(s, DMA_RX_LEN_IN) = len;
    REG(s, DMA_RX_LEN) = 0;
    REG(s, DMA_RX_IRQ_STAT) |= irqs;
}

/* Run an SPI transfer as soon as the DMA of each direction is set up */
static void geni_dma_spi(QcomGeniSeState *s)
{
    dma_addr_t addr = deposit64(REG(s, DMA_TX_PTR_L), 32, 32,
                                REG(s, DMA_TX_PTR_H));
    uint32_t tx = s->tx_left, rx = s->rx_left, len = MAX(tx, rx);
    uint32_t irqs = DMA_DONE | DMA_EOT;
    g_autofree uint8_t *buf = NULL;

    if (!s->m_active || (tx && !REG(s, DMA_TX_LEN)) ||
        (rx && !REG(s, DMA_RX_LEN))) {
        return;
    }
    tx = MIN(tx, REG(s, DMA_TX_LEN));
    rx = MIN(rx, REG(s, DMA_RX_LEN));
    buf = g_malloc0(len);
    if (tx) {
        if (dma_memory_read(&s->dma_as, addr, buf, tx,
                            MEMTXATTRS_UNSPECIFIED)) {
            irqs = DMA_AHB_ERR;
        }
        REG(s, DMA_TX_LEN) = 0;
        REG(s, DMA_TX_LEN_IN) = tx;
        REG(s, DMA_TX_IRQ_STAT) |= irqs;
    }
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = ssi_transfer(s->spi, buf[i]);
    }
    if (rx) {
        geni_dma_rx_data(s, buf, rx);
    }
    geni_m_done(s, IRQ_CMD_DONE);
}

static void geni_dma_rx(QcomGeniSeState *s, uint32_t len)
{
    if (geni_proto(s) == PROTO_SPI) {
        geni_dma_spi(s);
        return;
    }
    if (geni_proto(s) == PROTO_I2C) {
        if (s->m_active) {
            g_autofree uint8_t *buf = NULL;

            len = MIN(len, s->rx_left);
            buf = g_malloc(len);
            for (uint32_t i = 0; i < len; i++) {
                buf[i] = i2c_recv(s->i2c);
            }
            geni_dma_rx_data(s, buf, len);
            geni_i2c_finish(s);
        }
    } else {
        qemu_chr_fe_accept_input(&s->chr);
    }
}

uint32_t qcom_geni_se_gsi_i2c(QcomGeniSeState *s, uint8_t addr,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_len, bool stretch,
                              uint32_t *count)
{
    bool nack;

    *count = 0;
    if (geni_proto(s) != PROTO_I2C) {
        return IRQ_ILLEGAL_CMD;
    }
    nack = i2c_start_transfer(s->i2c, addr, !tx && rx);
    trace_qcom_geni_i2c(DEVICE(s)->canonical_path, addr, !tx && rx, nack);
    if (tx) {
        while (!nack && *count < tx_len) {
            nack = i2c_send(s->i2c, tx[*count]);
            *count += !nack;
        }
    } else if (!nack) {
        for (; *count < rx_len; (*count)++) {
            rx[*count] = i2c_recv(s->i2c);
        }
    }
    if (nack || !stretch) {
        i2c_end_transfer(s->i2c);
    }
    REG(s, GENI_M_GP_LENGTH) = *count;
    return nack ? IRQ_CMD_FAILURE | M_IRQ_GP1 | IRQ_CMD_DONE : 0;
}

uint32_t qcom_geni_se_gsi_spi(QcomGeniSeState *s,
                              const uint8_t *tx, size_t tx_len,
                              uint8_t *rx, size_t rx_len)
{
    if (geni_proto(s) != PROTO_SPI) {
        return IRQ_ILLEGAL_CMD;
    }
    for (size_t i = 0; i < MAX(tx_len, rx_len); i++) {
        uint8_t in = ssi_transfer(s->spi, i < tx_len ? tx[i] : 0);

        if (i < rx_len) {
            rx[i] = in;
        }
    }
    return 0;
}

static uint64_t geni_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomGeniSeState *s = opaque;
    uint32_t val = REG(s, offset);

    switch (offset) {
    case GENI_STATUS:
        val = (s->m_active ? STATUS_M_ACTIVE : 0) |
              (s->s_active ? STATUS_S_ACTIVE : 0);
        break;
    case GENI_CLK_CTRL_RO:
        val = REG(s, GENI_CLK_CTRL);
        break;
    case GENI_IF_DISABLE_RO:
        val = REG(s, FIFO_IF_DISABLE);
        break;
    case GENI_FW_REVISION_RO:
        val = REG(s, GENI_FW_REVISION);
        break;
    case GENI_S_FW_REVISION_RO:
        val = REG(s, GENI_S_FW_REVISION);
        break;
    case DMA_IF_EN_RO:
        val = REG(s, DMA_IF_EN);
        break;
    case GENI_RX_FIFO ... GENI_RX_FIFO + 0x3c:
        val = 0;
        if (s->rx_len) {
            unsigned n = MIN(4, s->rx_len);

            for (unsigned i = 0; i < n; i++) {
                val |= (uint32_t)s->rx_fifo[i] << (8 * i);
            }
            s->rx_len -= n;
            memmove(s->rx_fifo, s->rx_fifo + n, s->rx_len);
            if (geni_proto(s) == PROTO_UART) {
                if (s->s_active) {
                    qemu_chr_fe_accept_input(&s->chr);
                }
            } else {
                geni_run_fifo(s);
            }
            geni_update(s);
        }
        break;
    case GENI_TX_FIFO_STATUS:
        val = s->tx_words;
        break;
    case GENI_RX_FIFO_STATUS:
        val = geni_rx_words(s);
        if (val && !s->rx_left) {
            /*
             * The bytes of the last word, 1 to 4: the boot loader takes 0
             * as none. Linux takes 0 and 4 alike.
             */
            val |= RX_LAST |
                   ((((s->rx_len - 1) & 3) + 1) << RX_LAST_BYTES_SHIFT);
        }
        break;
    case GENI_IOS:
        /*
         * Idle lines. UART: receive data high, clear to send. I2C: both
         * have pull-ups.
         */
        val = geni_proto(s) == PROTO_I2C ? BIT(1) | BIT(0) : BIT(0);
        break;
    case SE_HW_PARAM_0:
    case SE_HW_PARAM_1:
        /* 32 bit wide FIFOs */
        val = 32 << 24 | QCOM_GENI_FIFO_WORDS << 16;
        break;
    }
    trace_qcom_geni_read(DEVICE(s)->canonical_path, offset, val);
    return val;
}

static void geni_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomGeniSeState *s = opaque;

    trace_qcom_geni_write(DEVICE(s)->canonical_path, offset, value);
    switch (offset) {
    case GENI_STATUS:
    case GENI_CLK_CTRL_RO ... GENI_S_FW_REVISION_RO:
    case GENI_M_IRQ_STATUS:
    case GENI_S_IRQ_STATUS:
    case GENI_TX_FIFO_STATUS:
    case GENI_RX_FIFO_STATUS:
    case DMA_TX_IRQ_STAT:
    case DMA_RX_IRQ_STAT:
    case SE_HW_PARAM_0:
    case SE_HW_PARAM_1:
    case DMA_IF_EN_RO:
        return;
    case GENI_M_CMD0:
        REG(s, offset) = value;
        geni_m_command(s, value);
        break;
    case GENI_M_CMD_CTRL:
        if (value & (CMD_CANCEL | CMD_ABORT)) {
            if (geni_proto(s) == PROTO_I2C && s->m_active) {
                i2c_end_transfer(s->i2c);
            }
            s->tx_words = 0;
            if (geni_proto(s) == PROTO_SPI) {
                s->rx_len = 0;
            }
            geni_m_done(s, IRQ_CMD_DONE |
                           (value & CMD_CANCEL ? IRQ_CMD_CANCEL : 0) |
                           (value & CMD_ABORT ? IRQ_CMD_ABORT : 0));
        }
        break;
    case GENI_S_CMD0:
        REG(s, offset) = value;
        s->s_active = extract32(value, 27, 5) == UART_START;
        qemu_chr_fe_accept_input(&s->chr);
        break;
    case GENI_S_CMD_CTRL:
        if (value & (CMD_CANCEL | CMD_ABORT)) {
            s->s_active = false;
            REG(s, GENI_S_IRQ_STATUS) |= IRQ_CMD_DONE |
                (value & CMD_CANCEL ? IRQ_CMD_CANCEL : 0) |
                (value & CMD_ABORT ? IRQ_CMD_ABORT : 0);
            if (REG(s, GENI_DMA_MODE_EN)) {
                REG(s, DMA_RX_IRQ_STAT) |= DMA_EOT;
            }
        }
        break;
    case GENI_M_IRQ_CLEAR:
        REG(s, GENI_M_IRQ_STATUS) &= ~value;
        break;
    case GENI_M_IRQ_EN_SET:
        REG(s, GENI_M_IRQ_EN) |= value;
        break;
    case GENI_M_IRQ_EN_CLEAR:
        REG(s, GENI_M_IRQ_EN) &= ~value;
        break;
    case GENI_S_IRQ_CLEAR:
        REG(s, GENI_S_IRQ_STATUS) &= ~value;
        break;
    case GENI_S_IRQ_EN_SET:
        REG(s, GENI_S_IRQ_EN) |= value;
        break;
    case GENI_S_IRQ_EN_CLEAR:
        REG(s, GENI_S_IRQ_EN) &= ~value;
        break;
    case GENI_TX_FIFO ... GENI_TX_FIFO + 0x3c:
        if (s->tx_words == QCOM_GENI_FIFO_WORDS) {
            REG(s, GENI_M_IRQ_STATUS) |= M_IRQ_TX_WR_ERR;
            break;
        }
        s->tx_fifo[s->tx_words++] = value;
        geni_run_fifo(s);
        break;
    case DMA_TX_LEN:
        REG(s, offset) = value;
        geni_dma_tx(s, value);
        break;
    case DMA_TX_IRQ_CLR:
        REG(s, DMA_TX_IRQ_STAT) &= ~value;
        break;
    case DMA_TX_IRQ_EN_SET:
        REG(s, DMA_TX_IRQ_EN) |= value;
        break;
    case DMA_TX_IRQ_EN_CLR:
        REG(s, DMA_TX_IRQ_EN) &= ~value;
        break;
    case DMA_TX_FSM_RST:
        REG(s, DMA_TX_LEN) = 0;
        REG(s, DMA_TX_IRQ_STAT) |= DMA_RESET_DONE;
        break;
    case DMA_RX_LEN:
        REG(s, offset) = value;
        /* Counts the bytes of this transfer, which begins here */
        REG(s, DMA_RX_LEN_IN) = 0;
        geni_dma_rx(s, value);
        break;
    case DMA_RX_IRQ_CLR:
        REG(s, DMA_RX_IRQ_STAT) &= ~value;
        break;
    case DMA_RX_IRQ_EN_SET:
        REG(s, DMA_RX_IRQ_EN) |= value;
        break;
    case DMA_RX_IRQ_EN_CLR:
        REG(s, DMA_RX_IRQ_EN) &= ~value;
        break;
    case DMA_RX_FSM_RST:
        REG(s, DMA_RX_LEN) = 0;
        REG(s, DMA_RX_IRQ_STAT) |= DMA_RESET_DONE;
        break;
    case DMA_RX_FLUSH:
        REG(s, DMA_RX_IRQ_STAT) |= DMA_FLUSH_DONE;
        break;
    default:
        REG(s, offset) = value;
        break;
    }
    geni_update(s);
}

static const MemoryRegionOps geni_ops = {
    .read = geni_read,
    .write = geni_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 8 },
};

static int geni_can_receive(void *opaque)
{
    QcomGeniSeState *s = opaque;

    if (geni_proto(s) != PROTO_UART || !s->s_active) {
        return 0;
    }
    if (REG(s, GENI_DMA_MODE_EN)) {
        return MIN(REG(s, DMA_RX_LEN), 4096);
    }
    /* A word which has been closed by the stale timer takes no more bytes */
    return s->rx_len ? 0 : sizeof(s->rx_fifo);
}

static void geni_receive(void *opaque, const uint8_t *buf, int size)
{
    QcomGeniSeState *s = opaque;

    if (REG(s, GENI_DMA_MODE_EN)) {
        geni_dma_rx_data(s, buf, size);
    } else {
        memcpy(s->rx_fifo, buf, size);
        s->rx_len = size;
    }
    geni_update(s);
}

static void geni_event(void *opaque, QEMUChrEvent event)
{
    QcomGeniSeState *s = opaque;

    if (event == CHR_EVENT_BREAK && s->s_active) {
        REG(s, GENI_S_IRQ_STATUS) |= S_IRQ_GP2 | S_IRQ_GP3;
        geni_update(s);
    }
}

static void geni_reset(DeviceState *dev)
{
    QcomGeniSeState *s = QCOM_GENI_SE(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->tx_words = 0;
    s->tx_left = 0;
    s->rx_len = 0;
    s->rx_left = 0;
    s->m_active = false;
    s->s_active = false;
    s->i2c_nack = false;
}

static void geni_realize(DeviceState *dev, Error **errp)
{
    QcomGeniSeState *s = QCOM_GENI_SE(dev);

    if (!s->dma) {
        error_setg(errp, "the dma property is not set");
        return;
    }
    address_space_init(&s->dma_as, s->dma, "qcom-geni-se");
    qemu_chr_fe_set_handlers(&s->chr, geni_can_receive, geni_receive,
                             geni_event, NULL, s, NULL, true);
}

static void geni_init(Object *obj)
{
    QcomGeniSeState *s = QCOM_GENI_SE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &geni_ops, s, TYPE_QCOM_GENI_SE,
                          QCOM_GENI_SE_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_irq(sbd, &s->irq);
    s->i2c = i2c_init_bus(DEVICE(obj), "i2c");
    s->spi = ssi_create_bus(DEVICE(obj), "spi");
}

static const VMStateDescription vmstate_geni = {
    .name = TYPE_QCOM_GENI_SE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomGeniSeState, QCOM_GENI_SE_SIZE / 4),
        VMSTATE_UINT32_ARRAY(tx_fifo, QcomGeniSeState, QCOM_GENI_FIFO_WORDS),
        VMSTATE_UINT32(tx_words, QcomGeniSeState),
        VMSTATE_UINT32(tx_left, QcomGeniSeState),
        VMSTATE_UINT8_ARRAY(rx_fifo, QcomGeniSeState,
                            QCOM_GENI_FIFO_WORDS * 4),
        VMSTATE_UINT32(rx_len, QcomGeniSeState),
        VMSTATE_UINT32(rx_left, QcomGeniSeState),
        VMSTATE_BOOL(m_active, QcomGeniSeState),
        VMSTATE_BOOL(s_active, QcomGeniSeState),
        VMSTATE_BOOL(i2c_nack, QcomGeniSeState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property geni_properties[] = {
    DEFINE_PROP_CHR("chardev", QcomGeniSeState, chr),
    DEFINE_PROP_LINK("dma", QcomGeniSeState, dma, TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void geni_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm GENI serial engine";
    dc->realize = geni_realize;
    dc->vmsd = &vmstate_geni;
    device_class_set_props(dc, geni_properties);
    device_class_set_legacy_reset(dc, geni_reset);
    set_bit(DEVICE_CATEGORY_INPUT, dc->categories);
}

static const TypeInfo geni_types[] = {
    {
        .name = TYPE_QCOM_GENI_SE,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomGeniSeState),
        .instance_init = geni_init,
        .class_init = geni_class_init,
    },
};
DEFINE_TYPES(geni_types)
