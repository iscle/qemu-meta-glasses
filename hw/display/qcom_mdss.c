/*
 * Qualcomm mobile display subsystem (MDSS)
 *
 * This has the display processing unit (DPU, also called MDP or SDE) of
 * version 9, DSI controllers of version 2.7 and their PHYs of version 5.2:
 *
 *  - interfaces have timing generators, which run at the rate of the pixel
 *    clock from the PLL in the PHY. They count frames and lines, and
 *    interrupt at each vertical sync.
 *  - control paths take new settings (flush) at the next vertical sync of
 *    their interface, or at once when that is not running.
 *  - bus clients halt on request.
 *  - DSI controllers fetch and send commands. The panel takes all of them. It
 *    answers reads with zeroes.
 *  - register DMA writes settings from memory into registers.
 *  - source pipes fetch RGB images, which layer mixers blend. With new settings
 *    this is done once, as the buffers do not change while they are shown. The
 *    console shows the picture of the first interface that runs.
 *
 * Not implemented: YUV images; scaling other than by repeating or leaving out
 * pixels; changes to the colours after the mixers (DSPP) and in the pipes;
 * write-back; command mode panels; DisplayPort. Registers without a function
 * keep what is written to them.
 *
 * The register layout is from Linux, where the vendor's and the upstream
 * driver agree except for where blocks begin.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "system/dma.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/display/qcom_mdss.h"
#include "hw/display/qcom_tile.h"
#include "migration/vmstate.h"
#include "trace.h"
#include "ui/console.h"

#define REG(s, offset)          ((s)->regs[(offset) / 4])

#define MDSS_HW_VERSION         0x0000
#define MDSS_INTR_STATUS        0x0010
#define   MDSS_INTR_MDP         BIT(0)
#define   MDSS_INTR_DSI(n)      BIT(4 + (n))

/* Groups of interrupts; the status is set regardless of the enable bits */
typedef struct MdssIntr {
    uint32_t enable;
    uint32_t status;
    uint32_t clear;
} MdssIntr;

#define INTF(n)                 (0x35000 + (n) * 0x1000)
#define INTF_INTR(n)            { INTF(n) + 0x1c0, INTF(n) + 0x1c4, \
                                  INTF(n) + 0x1c8 }
#define INTF_TEAR_INTR(n)       { INTF(n) + 0x800, INTF(n) + 0x804, \
                                  INTF(n) + 0x808 }

static const MdssIntr mdss_intrs[] = {
#define INTR_TOP                0
    { 0x1010, 0x1014, 0x1018 },
#define   INTR_TOP_VSYNC(intf)  BIT(25 + 2 * (intf))
#define INTR_TOP2               1
    { 0x1008, 0x100c, 0x102c },
#define   INTR_TOP2_START(ctl)  ((ctl) < 5 ? BIT(9 + (ctl)) : BIT(23))
    { 0x101c, 0x1020, 0x1024 },                         /* histograms */
    INTF_INTR(0), INTF_INTR(1), INTF_INTR(2), INTF_INTR(3),
    INTF_TEAR_INTR(1), INTF_TEAR_INTR(2),
};

/* Registers of an interface */
#define INTF_ENABLE             0x000
#define INTF_HSYNC_CTL          0x008
#define   HSYNC_PERIOD(x)       extract32(x, 16, 16)
#define INTF_VSYNC_PERIOD       0x00c   /* in pixel clocks */
#define INTF_FRAME_COUNT        0x0ac
#define INTF_LINE_COUNT         0x0b0
#define INTF_TIMESTAMP_0        0x214
#define INTF_TIMESTAMP_1        0x218
#define INTF_STATUS             0x26c
#define   STATUS_RUNNING        BIT(0)
#define   STATUS_FETCHING       BIT(1)

/* Registers of a control path */
#define CTL(n)                  (0x16000 + (n) * 0x1000)
#define CTL_FLUSH               0x018
#define CTL_START               0x01c
#define CTL_SW_RESET            0x030
#define CTL_REG_DMA_TRIGGER     0x0d4
#define   TRIGGER_QUEUE(q)      BIT((q) * 4)
#define CTL_INTF_ACTIVE         0x0f4
#define CTL_SUBBLOCK_FLUSH      0x100
#define CTL_SUBBLOCK_FLUSH_END  0x158

/* Source pipes: VIG, which can scale, then DMA. Each has two rectangles. */
#define NUM_VIG                 4
#define NUM_PIPES               10
#define SSPP(n)                 ((n) < NUM_VIG ? 0x05000 + (n) * 0x2000 : \
                                 0x25000 + ((n) - NUM_VIG) * 0x2000)
#define SSPP_SRC_SIZE           0x000
#define SSPP_SRC_XY             0x008
#define SSPP_OUT_SIZE           0x00c
#define SSPP_OUT_XY             0x010
#define SSPP_SRC_ADDR(plane)    (0x014 + (plane) * 4)
#define SSPP_YSTRIDE0           0x024
#define SSPP_FORMAT             0x030
#define   FORMAT_BPC(x, c)      extract32(x, (c) * 2, 2)
#define   FORMAT_ALPHA          BIT(8)
#define   FORMAT_BYTES(x)       (extract32(x, 9, 2) + 1)
#define   FORMAT_COUNT(x)       (extract32(x, 12, 2) + 1)
#define   FORMAT_10BIT          BIT(14)
#define   FORMAT_YUV            BIT(15)
#define   FORMAT_SOLID_FILL     BIT(22)
#define   FORMAT_TILED(x)       extract32(x, 30, 2)
#define SSPP_UNPACK_PATTERN     0x034
#define SSPP_OP_MODE            0x038
#define   OP_MODE_FLIP_LR       BIT(13)
#define   OP_MODE_FLIP_UD       BIT(14)
#define SSPP_CONSTANT_COLOR     0x03c
#define SSPP_UBWC_STATIC_CTRL   0x044
#define   UBWC_SWIZZLE(x)       extract32(x, 0, 3)
#define   UBWC_BANK_BIT(x)      (13 + extract32(x, 4, 2))
#define SSPP_OUT_SIZE_REC1      0x160
#define SSPP_OUT_XY_REC1        0x164
#define SSPP_SRC_XY_REC1        0x168
#define SSPP_SRC_SIZE_REC1      0x16c
#define SSPP_MULTIRECT          0x170
#define SSPP_FORMAT_REC1        0x174
#define SSPP_UNPACK_REC1        0x178
#define SSPP_OP_MODE_REC1       0x17c
#define SSPP_CONSTANT_REC1      0x180

/* Layer mixers */
#define NUM_LM                  6
#define NUM_STAGES              12
#define LM(n)                   (0x45000 + (n) * 0x1000)
#define LM_OUT_SIZE             0x004
#define LM_BORDER_COLOR_0       0x008
#define LM_BORDER_COLOR_1       0x010
#define LM_STAGE(n)             (0x020 + ((n) - 2) * 0x18)
#define LM_BLEND_OP             0x00
#define   BLEND_SEL(x)          extract32(x, 0, 2)
#define   BLEND_INV_ALPHA       BIT(2)
#define   BLEND_MOD_ALPHA       BIT(3)
#define   BLEND_INV_MOD_ALPHA   BIT(4)
#define LM_BLEND_CONST_ALPHA    0x04
#define LM_FILL_COLOR_0         0x08
#define LM_FILL_COLOR_1         0x0c

/* DSI controllers */
#define DSI(n)                  (0x94000 + (n) * 0x2000)
#define DSI_HW_VERSION          0x000
#define DSI_CTRL                0x004
#define   CTRL_ENABLE           BIT(0)
#define DSI_STATUS              0x008
#define DSI_FIFO_STATUS         0x00c
#define   FIFO_EMPTY            0x11110000      /* of the data lanes */
#define DSI_CMD_DMA_BASE        0x048
#define DSI_CMD_DMA_LEN         0x04c
#define DSI_ACK_ERR_STATUS      0x068
#define DSI_READ_DATA0          0x06c
#define DSI_READ_DATA3          0x078
#define DSI_CMD_DMA_TRIGGER     0x090
#define DSI_LANE_STATUS         0x0a8
#define DSI_LANE_CTRL           0x0ac
#define DSI_DLN0_PHY_ERR        0x0b4
#define DSI_TIMEOUT_STATUS      0x0c0
#define DSI_INTR                0x110
#define   INTR_CMD_DMA_DONE     BIT(0)
#define   INTR_VIDEO_DONE       BIT(16)
#define   INTR_BTA_DONE         BIT(20)
/* Status bits, which are cleared by writing 1; the enable bits are next */
#define   INTR_STATUS_MASK      0x11110101
#define DSI_SOFT_RESET          0x118
#define DSI_SIZE                0x400

/* Bits in the first word of a command in memory */
#define DSI_PACKET_TYPE(x)      extract32(x, 16, 6)
#define   PACKET_IS_READ(type)  ((type) == 0x04 || (type) == 0x14 || \
                                 (type) == 0x24 || (type) == 0x06)
#define DSI_PACKET_LONG         BIT(30)
#define DSI_PACKET_LAST         BIT(31)
#define DSI_PACKET_WC(x)        extract32(x, 0, 16)

/* DSI PHYs */
#define PHY(n)                  (0x95000 + (n) * 0x2000)
#define PHY_CLK_CFG0            0x010
#define PHY_CLK_CFG1            0x014
#define PHY_PLL_CNTRL           0x03c
#define PHY_LANE_CTRL1          0x0a4
#define PHY_STATUS              0x140
#define PHY_LANE_ULPS_N         0x148
#define PHY_LANE_STOP           0x14c
#define   PHY_LANES             0x1f
#define PHY_PLL_DEC             0x5e0
#define PHY_PLL_FRAC_LOW        0x5e4
#define PHY_PLL_FRAC_MID        0x5e8
#define PHY_PLL_FRAC_HIGH       0x5ec
#define PHY_PLL_OUTDIV          0x654
#define PHY_PLL_STATUS          0x6b0
#define PHY_SIZE                0x900
#define PHY_REF_HZ              19200000

/* Bus interface */
#define VBIF                    0xb0000
#define VBIF_HALT_REQ0          (VBIF + 0x200)
#define VBIF_HALT_REQ1          (VBIF + 0x208)
#define VBIF_HALT_ACK0          (VBIF + 0x204)
#define VBIF_HALT_ACK1          (VBIF + 0x20c)

/*
 * Register DMA, of which the vendor calls the first engine double buffered and
 * the second one single buffered. Each has queues for each control path.
 */
#define REG_DMA(n)              (0xac000 + (n) * 0x400)
#define REG_DMA_QUEUE(ctl, q)   (0x014 + (ctl) * 0x10 + (q) * 8)
#define   REG_DMA_DWORDS(x)     extract32(x, 0, 14)
#define   REG_DMA_READ          BIT(23)
#define   REG_DMA_LAST          BIT(24)
#define REG_DMA_DECODE_SEL      0x114
#define REG_DMA_INTR_STATUS     0x160
#define REG_DMA_INTR_CLEAR      0x1a0
#define REG_DMA_CTL_RESET(ctl)  (0x200 + (ctl) * 4)
#define REG_DMA_SIZE            0x400

/* Bits 31 to 28 of the first word of an operation */
enum {
    REG_DMA_OP_WRITE            = 1,
    REG_DMA_OP_MODIFY           = 2,
    REG_DMA_OP_WRITE_SAME       = 3,
    REG_DMA_OP_WRITE_INC        = 4,
    REG_DMA_OP_WRITE_LUT        = 5,
};
/* Otherwise the address is in each of the selected blocks */
#define REG_DMA_OP_ABSOLUTE     BIT(27)
#define REG_DMA_OP_ADDR(x)      extract32(x, 0, 21)

#define COUNTER_HZ              19200000

static void mdss_update_irq(QcomMdssState *s)
{
    uint32_t status = 0;

    for (int i = 0; i < ARRAY_SIZE(mdss_intrs); i++) {
        if (REG(s, mdss_intrs[i].status) & REG(s, mdss_intrs[i].enable)) {
            status |= MDSS_INTR_MDP;
        }
    }
    for (int i = 0; i < QCOM_MDSS_NUM_DSI; i++) {
        uint32_t intr = REG(s, DSI(i) + DSI_INTR);

        if (intr & (intr >> 1) & INTR_STATUS_MASK) {
            status |= MDSS_INTR_DSI(i);
        }
    }
    REG(s, MDSS_INTR_STATUS) = status;
    qemu_set_irq(s->irq, !!status);
}

static void mdss_raise(QcomMdssState *s, int group, uint32_t bits)
{
    REG(s, mdss_intrs[group].status) |= bits;
    mdss_update_irq(s);
}

/* Blocks which the decode select register can choose, by the bit for them */
static const uint32_t reg_dma_blocks[32] = {
    [0] = 0x05000, [1] = 0x07000, [2] = 0x09000, [3] = 0x0b000,     /* VIG */
    [5] = 0x25000, [6] = 0x27000, [7] = 0x29000, [8] = 0x2b000,     /* DMA */
    [9] = 0x2d000, [10] = 0x2f000,
    [17] = 0x55000, [18] = 0x57000, [19] = 0x59000, [20] = 0x5b000, /* DSPP */
};
/* Tables for gamma and local tone mapping, which have no use without pixels */
#define REG_DMA_TABLE_BLOCKS    (BIT(4) | BIT(21) | BIT(22) | BIT(23))

static void mdss_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size);

static void reg_dma_set(QcomMdssState *s, hwaddr offset, uint32_t mask,
                        uint32_t value)
{
    if (offset + 4 > QCOM_MDSS_MMIO_SIZE || offset & 3 ||
        (offset >= REG_DMA(0) && offset < REG_DMA(QCOM_MDSS_NUM_REG_DMA) &&
         offset != REG_DMA(0) + REG_DMA_DECODE_SEL)) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-mdss: register DMA to bad offset "
                      "0x%" HWADDR_PRIx "\n", offset);
        return;
    }
    mdss_write(s, offset, (REG(s, offset) & mask) | value, 4);
}

static void reg_dma_write(QcomMdssState *s, uint32_t op, uint32_t offset,
                          uint32_t mask, uint32_t value)
{
    uint32_t sel = REG(s, REG_DMA(0) + REG_DMA_DECODE_SEL);

    if (op & REG_DMA_OP_ABSOLUTE || sel & BIT(31)) {
        reg_dma_set(s, offset, mask, value);
        return;
    }
    for (int i = 0; i < 31; i++) {
        if (!(sel & BIT(i))) {
            continue;
        }
        if (reg_dma_blocks[i]) {
            reg_dma_set(s, reg_dma_blocks[i] + offset, mask, value);
        } else if (!(REG_DMA_TABLE_BLOCKS & BIT(i))) {
            qemu_log_mask(LOG_UNIMP, "qcom-mdss: register DMA to block %d\n",
                          i);
        }
    }
}

static void reg_dma_execute(QcomMdssState *s, const uint32_t *p, uint32_t n)
{
    uint32_t i = 0;

    while (n - i >= 2) {
        uint32_t op = p[i], addr = REG_DMA_OP_ADDR(op), count;

        switch (op >> 28) {
        case REG_DMA_OP_WRITE:
            reg_dma_write(s, op, addr, 0, p[i + 1]);
            i += 2;
            continue;
        case REG_DMA_OP_MODIFY:
            if (n - i < 3) {
                break;
            }
            reg_dma_write(s, op, addr, p[i + 1], p[i + 2]);
            i += 3;
            continue;
        case REG_DMA_OP_WRITE_SAME:
        case REG_DMA_OP_WRITE_INC:
        case REG_DMA_OP_WRITE_LUT:
            /* The tables have no use without pixels, and are not kept */
            count = REG_DMA_DWORDS(p[i + 1]);
            i += 2;
            if (count > n - i) {
                break;
            }
            for (uint32_t j = 0; j < count; j++, i++) {
                reg_dma_write(s, op, addr, 0, p[i]);
                if (op >> 28 == REG_DMA_OP_WRITE_INC) {
                    addr += 4;
                }
            }
            continue;
        }
        qemu_log_mask(LOG_UNIMP, "qcom-mdss: register DMA operation 0x%08x\n",
                      op);
        break;
    }
}

static QcomMdssRegDmaQueue *reg_dma_queue(QcomMdssState *s, int engine,
                                          int ctl, int q)
{
    return &s->reg_dma[(engine * QCOM_MDSS_NUM_CTL + ctl) * 2 + q];
}

static void reg_dma_run(QcomMdssState *s, int engine, int ctl, int q)
{
    QcomMdssRegDmaQueue *queue = reg_dma_queue(s, engine, ctl, q);
    uint32_t used = queue->used;
    /* The bits for the first four control paths are together */
    int done = ctl < 4 ? 16 + ctl + q * 5 : 25 + (ctl - 4) + q * 2;

    /* First, as an operation can write to the trigger */
    queue->used = 0;
    for (uint32_t i = 0; i < used; i++) {
        uint32_t cmd = queue->cmd[i], dwords = REG_DMA_DWORDS(cmd);
        g_autofree uint32_t *data = g_new(uint32_t, dwords);

        trace_qcom_mdss_reg_dma(engine, ctl, q, queue->addr[i], cmd);
        if (cmd & REG_DMA_READ) {
            qemu_log_mask(LOG_UNIMP, "qcom-mdss: register DMA read\n");
        } else if (dma_memory_read(&s->dma_as, queue->addr[i], data,
                                   dwords * 4, MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR, "qcom-mdss: register DMA cannot "
                          "read 0x%08x\n", queue->addr[i]);
        } else {
            for (uint32_t j = 0; j < dwords; j++) {
                data[j] = le32_to_cpu(data[j]);
            }
            reg_dma_execute(s, data, dwords);
        }
        if (cmd & REG_DMA_LAST) {
            REG(s, REG_DMA(engine) + REG_DMA_INTR_STATUS) |= BIT(done);
        }
    }
}

static bool reg_dma_reg_write(QcomMdssState *s, hwaddr offset, uint32_t value)
{
    int engine = (offset - REG_DMA(0)) / REG_DMA_SIZE;
    hwaddr reg = (offset - REG_DMA(0)) % REG_DMA_SIZE;

    if (offset < REG_DMA(0) || engine >= QCOM_MDSS_NUM_REG_DMA) {
        return false;
    }
    if (reg == REG_DMA_INTR_STATUS) {
        return true;
    }
    if (reg == REG_DMA_INTR_CLEAR) {
        REG(s, REG_DMA(engine) + REG_DMA_INTR_STATUS) &= ~value;
        return true;
    }
    for (int ctl = 0; ctl < QCOM_MDSS_NUM_CTL; ctl++) {
        if (reg == REG_DMA_CTL_RESET(ctl)) {
            /* Is done at once */
            reg_dma_queue(s, engine, ctl, 0)->used = 0;
            reg_dma_queue(s, engine, ctl, 1)->used = 0;
            return true;
        }
        for (int q = 0; q < 2; q++) {
            QcomMdssRegDmaQueue *queue = reg_dma_queue(s, engine, ctl, q);

            if (reg != REG_DMA_QUEUE(ctl, q) + 4) {
                continue;
            }
            if (queue->used == QCOM_MDSS_REG_DMA_DEPTH) {
                qemu_log_mask(LOG_GUEST_ERROR, "qcom-mdss: queue of the "
                              "register DMA is full\n");
                return true;
            }
            queue->addr[queue->used] = REG(s, offset - 4);
            queue->cmd[queue->used] = value;
            queue->used++;
        }
    }
    return false;
}

/*
 * In which stage of a mixer a control path has each pipe. The fields have 3
 * bits with the fourth one elsewhere, or 4 bits.
 */
typedef struct CtlLayerField {
    uint8_t reg;                /* of the fields, 0 to 4 */
    uint8_t shift;
    uint8_t ext_shift;
} CtlLayerField;

static const CtlLayerField ctl_layer_fields[NUM_PIPES][2] = {
    { { 0, 0, 0 }, { 3, 0 } },          /* VIG 0 */
    { { 0, 3, 2 }, { 3, 4 } },
    { { 0, 6, 4 }, { 3, 8 } },
    { { 0, 26, 6 }, { 3, 12 } },
    { { 0, 18, 16 }, { 2, 8 } },        /* DMA 0 */
    { { 0, 21, 18 }, { 2, 12 } },
    { { 2, 0 }, { 2, 16 } },
    { { 2, 4 }, { 2, 20 } },
    { { 4, 0 }, { 4, 8 } },
    { { 4, 4 }, { 4, 12 } },
};

static unsigned ctl_pipe_stage(QcomMdssState *s, int ctl, int lm, int pipe,
                               int rect)
{
    static const uint32_t regs[] = { 0x00, 0x40, 0x70, 0xa0, 0xb8 };
    const CtlLayerField *f = &ctl_layer_fields[pipe][rect];
    uint32_t offset = CTL(ctl) + lm * 4;

    if (f->reg) {
        return extract32(REG(s, offset + regs[f->reg]), f->shift, 4);
    }
    /* The last mixer has its register after the others */
    return extract32(REG(s, lm == 5 ? CTL(ctl) + 0x24 : offset),
                     f->shift, 3) |
           extract32(REG(s, offset + regs[1]), f->ext_shift, 1) << 3;
}

/* Colours have 8 bits each, as the surfaces of the console */
typedef struct MdssPixel {
    uint8_t c[4];               /* green, blue, red, alpha as in the pattern */
} MdssPixel;

typedef struct MdssLayer {
    uint32_t src_size, src_xy, out_size, out_xy;
    uint32_t format, unpack, op_mode, color;
    uint32_t addr, pitch, ubwc;
} MdssLayer;

static uint8_t scale_to_8bit(uint32_t value, unsigned bits)
{
    return bits ? value * 255 / ((1 << bits) - 1) : 255;
}

/* Get pixels of an image in the order of the output */
static MdssPixel *mdss_fetch(QcomMdssState *s, const MdssLayer *l)
{
    unsigned src_w = extract32(l->src_size, 0, 16);
    unsigned src_h = extract32(l->src_size, 16, 16);
    unsigned src_x = extract32(l->src_xy, 0, 16);
    unsigned src_y = extract32(l->src_xy, 16, 16);
    unsigned w = extract32(l->out_size, 0, 16);
    unsigned h = extract32(l->out_size, 16, 16);
    unsigned bytes = FORMAT_BYTES(l->format);
    unsigned count = FORMAT_COUNT(l->format);
    unsigned rows = src_y + src_h, shift[4] = {}, bits[4] = {}, comp[4] = {};
    g_autofree uint8_t *data = NULL;
    g_autofree MdssPixel *out = g_try_new(MdssPixel, (size_t)w * h);
    QcomTile tile;
    size_t size;

    if (!out) {
        return NULL;
    }
    if (l->format & FORMAT_SOLID_FILL) {
        MdssPixel color;

        /* ABGR with 8 bits each */
        color.c[2] = l->color;
        color.c[0] = l->color >> 8;
        color.c[1] = l->color >> 16;
        color.c[3] = l->color >> 24;
        for (size_t i = 0; i < (size_t)w * h; i++) {
            out[i] = color;
        }
        return g_steal_pointer(&out);
    }
    if (l->format & FORMAT_YUV || extract32(l->format, 19, 2)) {
        qemu_log_mask(LOG_UNIMP, "qcom-mdss: format 0x%08x\n", l->format);
        return NULL;
    }

    if (FORMAT_TILED(l->format)) {
        QcomTileConfig config = {
            .highest_bank_bit = UBWC_BANK_BIT(l->ubwc),
            .swizzle_levels = UBWC_SWIZZLE(l->ubwc),
            /* Always so with UBWC 3.1, like for the GPU */
            .macrotile_8ch = true,
        };

        if (bytes == 3) {
            return NULL;
        }
        qcom_tile_init(&tile, &config, bytes, false, l->pitch);
        rows = ROUND_UP(rows, 4 << tile.height_shift);
    }
    if ((src_x + src_w) * bytes > l->pitch || !src_w || !src_h) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-mdss: bad image of 0x%08x pixels "
                      "with pitch %u\n", l->src_size, l->pitch);
        return NULL;
    }
    size = (size_t)l->pitch * rows;
    data = g_try_malloc(size);
    if (!data || dma_memory_read(&s->dma_as, l->addr, data, size,
                                 MEMTXATTRS_UNSPECIFIED)) {
        qemu_log_mask(LOG_GUEST_ERROR, "qcom-mdss: cannot read image at 0x%08x"
                      "\n", l->addr);
        return NULL;
    }

    /* The pattern has the component of each field, the lowest one first */
    for (unsigned i = 0, pos = 0; i < count; i++) {
        unsigned c = extract32(l->unpack, i * 8, 2);
        unsigned bpc = FORMAT_BPC(l->format, c);

        comp[i] = c;
        shift[i] = pos;
        if (l->format & FORMAT_10BIT) {
            bits[i] = c == 3 ? 2 : 10;
        } else {
            bits[i] = c == 3 ? (bpc ? bpc * 2 + 2 : 1) :
                      bpc == 3 ? 8 : 4 + bpc;
        }
        pos += bits[i];
    }
    for (unsigned y = 0; y < h; y++) {
        unsigned sy = (uint64_t)y * src_h / h;

        if (l->op_mode & OP_MODE_FLIP_UD) {
            sy = src_h - 1 - sy;
        }
        sy += src_y;
        for (unsigned x = 0; x < w; x++) {
            MdssPixel *p = &out[(size_t)y * w + x];
            unsigned sx = w == src_w ? x : (uint64_t)x * src_w / w;
            uint32_t value = 0;
            size_t offset;

            if (l->op_mode & OP_MODE_FLIP_LR) {
                sx = src_w - 1 - sx;
            }
            sx += src_x;
            offset = FORMAT_TILED(l->format) ? qcom_tile_offset(&tile, sx, sy) :
                     (size_t)sy * l->pitch + sx * bytes;
            if (offset + bytes > size) {
                continue;
            }
            if (bytes == 4) {
                value = ldl_le_p(data + offset);
            } else {
                for (unsigned i = 0; i < bytes; i++) {
                    value |= data[offset + i] << (i * 8);
                }
            }
            p->c[3] = 255;
            for (unsigned i = 0; i < count; i++) {
                uint32_t v = extract32(value, shift[i], bits[i]);

                p->c[comp[i]] = bits[i] == 8 ? v : scale_to_8bit(v, bits[i]);
            }
            if (!(l->format & FORMAT_ALPHA)) {
                p->c[3] = 255;
            }
        }
    }
    return g_steal_pointer(&out);
}

static unsigned blend_factor(uint32_t op, uint32_t const_alpha, uint8_t fg,
                             uint8_t bg)
{
    uint8_t alpha[4] = { const_alpha >> 16, const_alpha, fg, bg };
    unsigned a = alpha[BLEND_SEL(op)];

    if (op & BLEND_INV_ALPHA) {
        a = 255 - a;
    }
    if (op & BLEND_MOD_ALPHA) {
        unsigned mod = alpha[BLEND_SEL(op) ^ 2];

        if (op & BLEND_INV_MOD_ALPHA) {
            mod = 255 - mod;
        }
        a = (a * mod + 127) / 255;
    }
    return a;
}

static void mdss_blend(QcomMdssState *s, const MdssLayer *l, int lm,
                       unsigned stage, MdssPixel *mix, unsigned mix_w,
                       unsigned mix_h)
{
    unsigned w = extract32(l->out_size, 0, 16);
    unsigned h = extract32(l->out_size, 16, 16);
    unsigned out_x = extract32(l->out_xy, 0, 16);
    unsigned out_y = extract32(l->out_xy, 16, 16);
    g_autofree MdssPixel *image = mdss_fetch(s, l);
    uint32_t op = 0, const_alpha = 0xff0000;

    trace_qcom_mdss_layer(lm, stage, l->format, l->addr, l->out_size,
                          l->out_xy);
    if (!image) {
        return;
    }
    if (stage > 1) {
        op = REG(s, LM(lm) + LM_STAGE(stage) + LM_BLEND_OP);
        const_alpha = REG(s, LM(lm) + LM_STAGE(stage) + LM_BLEND_CONST_ALPHA);
    }
    for (unsigned y = 0; y < h && y + out_y < mix_h; y++) {
        const MdssPixel *fg = &image[(size_t)y * w];
        MdssPixel *bg = &mix[(size_t)(y + out_y) * mix_w + out_x];

        for (unsigned x = 0; x < w && x + out_x < mix_w; x++, fg++, bg++) {
            unsigned fa = blend_factor(op, const_alpha, fg->c[3], bg->c[3]);
            unsigned ba = blend_factor(op >> 8, const_alpha, fg->c[3],
                                       bg->c[3]);

            if (fa == 255 && ba == 0) {
                *bg = *fg;
                continue;
            }
            for (int i = 0; i < 4; i++) {
                bg->c[i] = MIN((fg->c[i] * fa + bg->c[i] * ba + 127) / 255,
                               255);
            }
        }
    }
}

static void mdss_get_layer(QcomMdssState *s, int pipe, int rect, MdssLayer *l)
{
    const uint32_t *r = &REG(s, SSPP(pipe));
    bool solo = !(r[SSPP_MULTIRECT / 4] & 3);

    if (rect) {
        l->src_size = r[SSPP_SRC_SIZE_REC1 / 4];
        l->src_xy = r[SSPP_SRC_XY_REC1 / 4];
        l->out_size = r[SSPP_OUT_SIZE_REC1 / 4];
        l->out_xy = r[SSPP_OUT_XY_REC1 / 4];
        l->format = r[SSPP_FORMAT_REC1 / 4];
        l->unpack = r[SSPP_UNPACK_REC1 / 4];
        l->op_mode = r[SSPP_OP_MODE_REC1 / 4];
        l->color = r[SSPP_CONSTANT_REC1 / 4];
    } else {
        l->src_size = r[SSPP_SRC_SIZE / 4];
        l->src_xy = r[SSPP_SRC_XY / 4];
        l->out_size = r[SSPP_OUT_SIZE / 4];
        l->out_xy = r[SSPP_OUT_XY / 4];
        l->format = r[SSPP_FORMAT / 4];
        l->unpack = r[SSPP_UNPACK_PATTERN / 4];
        l->op_mode = r[SSPP_OP_MODE / 4];
        l->color = r[SSPP_CONSTANT_COLOR / 4];
    }
    l->addr = r[SSPP_SRC_ADDR(rect && !solo ? 1 : 0) / 4];
    l->pitch = extract32(r[SSPP_YSTRIDE0 / 4], rect ? 16 : 0, 16);
    l->ubwc = r[SSPP_UBWC_STATIC_CTRL / 4];
}

static MdssPixel *mdss_mix(QcomMdssState *s, int ctl, int lm, unsigned w,
                           unsigned h)
{
    uint32_t border0 = REG(s, LM(lm) + LM_BORDER_COLOR_0);
    uint32_t border1 = REG(s, LM(lm) + LM_BORDER_COLOR_1);
    MdssPixel *mix = g_new(MdssPixel, (size_t)w * h);
    /* With 12 bits each, in the same order as in patterns */
    MdssPixel border = { {
        extract32(border0, 4, 8), extract32(border0, 20, 8),
        extract32(border1, 4, 8), extract32(border1, 20, 8),
    } };

    for (size_t i = 0; i < (size_t)w * h; i++) {
        mix[i] = border;
    }
    for (unsigned stage = 1; stage < NUM_STAGES; stage++) {
        for (int pipe = 0; pipe < NUM_PIPES; pipe++) {
            for (int rect = 0; rect < 2; rect++) {
                MdssLayer layer;

                if (ctl_pipe_stage(s, ctl, lm, pipe, rect) == stage) {
                    mdss_get_layer(s, pipe, rect, &layer);
                    mdss_blend(s, &layer, lm, stage, mix, w, h);
                }
            }
        }
    }
    return mix;
}

/* Draw what a control path sends to its interface */
static void mdss_draw(QcomMdssState *s, int ctl)
{
    DisplaySurface *surface;
    bool turned = s->rotation == 90 || s->rotation == 270;
    unsigned width = 0, height = 0, left = 0;
    bool active[NUM_LM] = {};

    if (!s->con) {
        return;
    }
    surface = qemu_console_surface(s->con);

    for (int lm = 0; lm < NUM_LM; lm++) {
        uint32_t size = REG(s, LM(lm) + LM_OUT_SIZE);

        /* Software always enables the border colour of the mixers in use */
        active[lm] = REG(s, CTL(ctl) + (lm == 5 ? 0x24 : lm * 4)) && size;
        if (active[lm]) {
            width += extract32(size, 0, 16);
            height = MAX(height, extract32(size, 16, 16));
        }
    }
    if (!width || !height || width > 8192 || height > 8192) {
        return;
    }
    if (surface_width(surface) != (turned ? height : width) ||
        surface_height(surface) != (turned ? width : height) ||
        surface_format(surface) != PIXMAN_x8r8g8b8) {
        qemu_console_resize(s->con, turned ? height : width,
                            turned ? width : height);
        surface = qemu_console_surface(s->con);
    }
    for (int lm = 0; lm < NUM_LM; lm++) {
        uint32_t size = REG(s, LM(lm) + LM_OUT_SIZE);
        unsigned w = extract32(size, 0, 16), h = extract32(size, 16, 16);
        g_autofree MdssPixel *mix = NULL;

        if (!active[lm]) {
            continue;
        }
        mix = mdss_mix(s, ctl, lm, w, h);
        for (unsigned y = 0; y < h; y++) {
            uint8_t *data = surface_data(surface);
            ptrdiff_t stride = surface_stride(surface), step = 4;

            /* Where the first pixel of the line goes, and the next ones */
            switch (s->rotation) {
            case 90:
                data += left * stride + (height - 1 - y) * 4;
                step = stride;
                break;
            case 180:
                data += (height - 1 - y) * stride + (width - 1 - left) * 4;
                step = -4;
                break;
            case 270:
                data += (width - 1 - left) * stride + y * 4;
                step = -stride;
                break;
            default:
                data += y * stride + left * 4;
            }
            for (unsigned x = 0; x < w; x++, data += step) {
                const MdssPixel *p = &mix[(size_t)y * w + x];

                *(uint32_t *)data = p->c[2] << 16 | p->c[0] << 8 | p->c[1];
            }
        }
        left += w;
    }
    qemu_console_update_full(s->con);
}

/* Without a signal, the panel is dark */
static void mdss_blank(QcomMdssState *s)
{
    DisplaySurface *surface;

    if (!s->con) {
        return;
    }
    surface = qemu_console_surface(s->con);
    memset(surface_data(surface), 0,
           (size_t)surface_stride(surface) * surface_height(surface));
    qemu_console_update_full(s->con);
}

static void mdss_invalidate(void *opaque)
{
    QcomMdssState *s = opaque;

    s->redraw = true;
}

/* Drawing is done with the frames of the interface */
static const GraphicHwOps mdss_console_ops = {
    .invalidate = mdss_invalidate,
};

static void ctl_flush(QcomMdssState *s, int n)
{
    /* Nobody else starts the second engine */
    reg_dma_run(s, 1, n, 0);
    reg_dma_run(s, 1, n, 1);
    REG(s, CTL(n) + CTL_FLUSH) = 0;
    memset(&REG(s, CTL(n) + CTL_SUBBLOCK_FLUSH), 0,
           CTL_SUBBLOCK_FLUSH_END - CTL_SUBBLOCK_FLUSH);
}

/* Output of the PLL of a PHY for pixels, in Hz */
static uint64_t phy_pixel_clock(QcomMdssState *s, int n)
{
    uint32_t cfg0 = REG(s, PHY(n) + PHY_CLK_CFG0);
    uint32_t frac = (REG(s, PHY(n) + PHY_PLL_FRAC_LOW) & 0xff) |
                    (REG(s, PHY(n) + PHY_PLL_FRAC_MID) & 0xff) << 8 |
                    (REG(s, PHY(n) + PHY_PLL_FRAC_HIGH) & 0x3) << 16;
    uint64_t dec = REG(s, PHY(n) + PHY_PLL_DEC) & 0xff;
    uint64_t clk = ((dec << 18 | frac) * 2 * PHY_REF_HZ) >> 18;
    unsigned bit_div = MAX(cfg0 & 0xf, 1), pixel_div = MAX(cfg0 >> 4 & 0xf, 1);

    if (!(REG(s, PHY(n) + PHY_PLL_CNTRL) & 1)) {
        return 0;
    }
    clk >>= REG(s, PHY(n) + PHY_PLL_OUTDIV) & 3;
    switch (REG(s, PHY(n) + PHY_CLK_CFG1) & 3) {
    case 0:
        return clk / bit_div / pixel_div;
    case 1:
        return clk / bit_div / 2 / pixel_div;
    default:
        return clk / 4 / pixel_div;
    }
}

/* Duration of a frame in ns, or 0 if there are no frames */
static int64_t intf_period(QcomMdssState *s, int n)
{
    uint64_t clock = 0;

    if (!(REG(s, INTF(n) + INTF_ENABLE) & 1)) {
        return 0;
    }
    if (n == 1 || n == 2) {
        clock = phy_pixel_clock(s, n - 1);
        /* Both can use the same PLL */
        clock = clock ?: phy_pixel_clock(s, 2 - n);
    }
    if (!clock) {
        return 0;
    }
    return muldiv64(REG(s, INTF(n) + INTF_VSYNC_PERIOD),
                    NANOSECONDS_PER_SECOND, clock);
}

static uint32_t intf_line(QcomMdssState *s, int n)
{
    uint32_t hsync = HSYNC_PERIOD(REG(s, INTF(n) + INTF_HSYNC_CTL));
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = intf_period(s, n);

    if (!period || !hsync) {
        return 0;
    }
    return muldiv64((now - s->intf[n].frame_start) % period,
                    REG(s, INTF(n) + INTF_VSYNC_PERIOD) / hsync, period);
}

static void intf_update(QcomMdssState *s, int n)
{
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = intf_period(s, n);

    if (!period) {
        if (timer_pending(s->intf[n].timer)) {
            timer_del(s->intf[n].timer);
            mdss_blank(s);
        }
    } else if (!timer_pending(s->intf[n].timer)) {
        trace_qcom_mdss_intf_start(n, period);
        s->intf[n].frame_start = now;
        timer_mod(s->intf[n].timer, now + period);
    }
}

static void intf_vsync(void *opaque)
{
    QcomMdssIntf *intf = opaque;
    QcomMdssState *s = intf->mdss;
    int n = intf - s->intf;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    uint64_t counter = muldiv64(now, COUNTER_HZ, NANOSECONDS_PER_SECOND);

    intf->frames++;
    intf->frame_start = now;
    REG(s, INTF(n) + INTF_TIMESTAMP_0) = counter;
    REG(s, INTF(n) + INTF_TIMESTAMP_1) = counter >> 32;
    for (int i = 0; i < QCOM_MDSS_NUM_CTL; i++) {
        if (REG(s, CTL(i) + CTL_INTF_ACTIVE) & BIT(n)) {
            bool flush = REG(s, CTL(i) + CTL_FLUSH) || s->redraw;

            ctl_flush(s, i);
            if (flush) {
                mdss_draw(s, i);
                s->redraw = false;
            }
        }
    }
    if (n == 1 || n == 2) {
        REG(s, DSI(n - 1) + DSI_INTR) |= INTR_VIDEO_DONE;
    }
    mdss_raise(s, INTR_TOP, INTR_TOP_VSYNC(n));
    intf_update(s, n);
}

static bool ctl_is_running(QcomMdssState *s, int n)
{
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        if ((REG(s, CTL(n) + CTL_INTF_ACTIVE) & BIT(i)) &&
            timer_pending(s->intf[i].timer)) {
            return true;
        }
    }
    return false;
}

static void dsi_command(QcomMdssState *s, int n)
{
    dma_addr_t addr = REG(s, DSI(n) + DSI_CMD_DMA_BASE);
    uint32_t len = REG(s, DSI(n) + DSI_CMD_DMA_LEN) & 0xffffff;
    uint32_t done = INTR_CMD_DMA_DONE;

    if (!(REG(s, DSI(n) + DSI_CTRL) & CTRL_ENABLE)) {
        return;
    }
    while (len >= 4) {
        uint32_t head, type, size = 4;

        if (ldl_le_dma(&s->dma_as, addr, &head, MEMTXATTRS_UNSPECIFIED)) {
            qemu_log_mask(LOG_GUEST_ERROR, "%s: cannot read command at 0x%"
                          PRIx64 "\n", TYPE_QCOM_MDSS, addr);
            break;
        }
        type = DSI_PACKET_TYPE(head);
        if (head & DSI_PACKET_LONG) {
            size += ROUND_UP(DSI_PACKET_WC(head), 4);
        }
        trace_qcom_mdss_dsi_command(n, type, head & 0xffff);
        if (PACKET_IS_READ(type)) {
            /* A short response with two bytes */
            for (int i = DSI_READ_DATA0; i <= DSI_READ_DATA3; i += 4) {
                REG(s, DSI(n) + i) = 0;
            }
            REG(s, DSI(n) + DSI_READ_DATA0) = cpu_to_be32(0x22);
            done |= INTR_BTA_DONE;
        }
        if ((head & DSI_PACKET_LAST) || size >= len) {
            break;
        }
        addr += size;
        len -= size;
    }
    REG(s, DSI(n) + DSI_INTR) |= done;
    mdss_update_irq(s);
}

static uint32_t dsi_read(QcomMdssState *s, int n, hwaddr offset)
{
    uint32_t ctrl;

    switch (offset) {
    case DSI_STATUS:
        return 0;
    case DSI_FIFO_STATUS:
        return FIFO_EMPTY;
    case DSI_LANE_STATUS:
        /* Lanes are in the stop state, or in ULPS on request until exit */
        ctrl = REG(s, DSI(n) + DSI_LANE_CTRL);
        ctrl = ctrl & ~(ctrl >> 8) & PHY_LANES;
        return (PHY_LANES & ~ctrl) << 8 | (PHY_LANES & ~ctrl);
    default:
        return REG(s, DSI(n) + offset);
    }
}

static void dsi_write(QcomMdssState *s, int n, hwaddr offset, uint32_t value)
{
    uint32_t *reg = &REG(s, DSI(n) + offset);

    switch (offset) {
    case DSI_HW_VERSION:
    case DSI_STATUS:
    case DSI_FIFO_STATUS:
    case DSI_READ_DATA0 ... DSI_READ_DATA3:
    case DSI_LANE_STATUS:
        break;
    case DSI_ACK_ERR_STATUS:
    case DSI_DLN0_PHY_ERR:
    case DSI_TIMEOUT_STATUS:
        *reg &= ~value;
        break;
    case DSI_INTR:
        *reg = (value & ~INTR_STATUS_MASK) | (*reg & ~value & INTR_STATUS_MASK);
        mdss_update_irq(s);
        break;
    case DSI_CMD_DMA_TRIGGER:
        if (value & 1) {
            dsi_command(s, n);
        }
        break;
    default:
        *reg = value;
        break;
    }
}

static uint32_t phy_read(QcomMdssState *s, int n, hwaddr offset)
{
    switch (offset) {
    case PHY_STATUS:
        return 1;
    case PHY_LANE_ULPS_N:
    case PHY_LANE_STOP:
        return PHY_LANES & ~REG(s, PHY(n) + PHY_LANE_CTRL1);
    case PHY_PLL_STATUS:
        return REG(s, PHY(n) + PHY_PLL_CNTRL) & 1;
    default:
        return REG(s, PHY(n) + offset);
    }
}

static uint64_t mdss_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomMdssState *s = opaque;
    uint32_t value = REG(s, offset);

    for (int i = 0; i < QCOM_MDSS_NUM_DSI; i++) {
        if (offset - DSI(i) < DSI_SIZE) {
            value = dsi_read(s, i, offset - DSI(i));
        } else if (offset - PHY(i) < PHY_SIZE) {
            value = phy_read(s, i, offset - PHY(i));
        }
    }
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        if (offset == INTF(i) + INTF_FRAME_COUNT) {
            value = s->intf[i].frames;
        } else if (offset == INTF(i) + INTF_LINE_COUNT) {
            value = intf_line(s, i);
        } else if (offset == INTF(i) + INTF_STATUS) {
            value = timer_pending(s->intf[i].timer) ?
                    STATUS_RUNNING | STATUS_FETCHING : 0;
        }
    }
    trace_qcom_mdss_read(offset, value);
    return value;
}

static bool mdss_intr_write(QcomMdssState *s, hwaddr offset, uint32_t value)
{
    for (int i = 0; i < ARRAY_SIZE(mdss_intrs); i++) {
        if (offset == mdss_intrs[i].enable) {
            REG(s, offset) = value;
        } else if (offset == mdss_intrs[i].clear) {
            REG(s, mdss_intrs[i].status) &= ~value;
        } else if (offset != mdss_intrs[i].status) {
            continue;
        }
        mdss_update_irq(s);
        return true;
    }
    return false;
}

static bool ctl_write(QcomMdssState *s, hwaddr offset, uint32_t value)
{
    int n;

    if (offset < CTL(0) || offset >= CTL(QCOM_MDSS_NUM_CTL)) {
        return false;
    }
    n = (offset - CTL(0)) / 0x1000;
    switch (offset - CTL(n)) {
    case CTL_FLUSH:
        REG(s, offset) |= value;
        if (!ctl_is_running(s, n)) {
            ctl_flush(s, n);
        }
        return true;
    case CTL_START:
        mdss_raise(s, INTR_TOP2, INTR_TOP2_START(n));
        return true;
    case CTL_REG_DMA_TRIGGER:
        for (int q = 0; q < 2; q++) {
            if (value & TRIGGER_QUEUE(q)) {
                reg_dma_run(s, 0, n, q);
            }
        }
        return true;
    case CTL_SW_RESET:
        /* Is done at once */
        return true;
    }
    return false;
}

static void mdss_write(void *opaque, hwaddr offset, uint64_t value,
                       unsigned size)
{
    QcomMdssState *s = opaque;

    trace_qcom_mdss_write(offset, value);
    for (int i = 0; i < QCOM_MDSS_NUM_DSI; i++) {
        if (offset - DSI(i) < DSI_SIZE) {
            dsi_write(s, i, offset - DSI(i), value);
            return;
        }
    }
    if (mdss_intr_write(s, offset, value) || ctl_write(s, offset, value) ||
        reg_dma_reg_write(s, offset, value)) {
        return;
    }

    switch (offset) {
    case MDSS_HW_VERSION:
    case MDSS_INTR_STATUS:
    case VBIF_HALT_ACK0:
    case VBIF_HALT_ACK1:
        return;
    case VBIF_HALT_REQ0:
    case VBIF_HALT_REQ1:
        /* There is no traffic to wait for */
        REG(s, offset + 4) = value;
        break;
    }
    REG(s, offset) = value;
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        if (offset == INTF(i) + INTF_ENABLE) {
            intf_update(s, i);
        }
    }
    for (int i = 0; i < QCOM_MDSS_NUM_DSI; i++) {
        if (offset == PHY(i) + PHY_PLL_CNTRL) {
            intf_update(s, 1);
            intf_update(s, 2);
        }
    }
}

static const MemoryRegionOps mdss_ops = {
    .read = mdss_read,
    .write = mdss_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void mdss_reset(DeviceState *dev)
{
    QcomMdssState *s = QCOM_MDSS(dev);

    memset(s->regs, 0, sizeof(s->regs));
    memset(s->reg_dma, 0, sizeof(s->reg_dma));
    REG(s, MDSS_HW_VERSION) = s->version;
    for (int i = 0; i < QCOM_MDSS_NUM_DSI; i++) {
        REG(s, DSI(i) + DSI_HW_VERSION) = s->dsi_version;
    }
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        s->intf[i].frames = 0;
        s->intf[i].frame_start = 0;
        timer_del(s->intf[i].timer);
    }
}

static void mdss_realize(DeviceState *dev, Error **errp)
{
    QcomMdssState *s = QCOM_MDSS(dev);

    if (!s->dma_mr) {
        error_setg(errp, "dma property was not set");
        return;
    }
    if (s->rotation % 90 || s->rotation > 270) {
        error_setg(errp, "rotation must be 0, 90, 180 or 270");
        return;
    }
    address_space_init(&s->dma_as, s->dma_mr, TYPE_QCOM_MDSS);
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        s->intf[i].mdss = s;
        s->intf[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, intf_vsync,
                                        &s->intf[i]);
    }
    if (s->panel) {
        s->con = qemu_graphic_console_create(dev, 0, &mdss_console_ops, s);
    }
}

static void mdss_unrealize(DeviceState *dev)
{
    QcomMdssState *s = QCOM_MDSS(dev);

    if (s->con) {
        qemu_graphic_console_close(s->con);
    }
    for (int i = 0; i < QCOM_MDSS_NUM_INTF; i++) {
        timer_free(s->intf[i].timer);
    }
    address_space_destroy(&s->dma_as);
}

static void mdss_init(Object *obj)
{
    QcomMdssState *s = QCOM_MDSS(obj);

    memory_region_init_io(&s->iomem, obj, &mdss_ops, s, TYPE_QCOM_MDSS,
                          QCOM_MDSS_MMIO_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->irq);
}

static const VMStateDescription vmstate_mdss_intf = {
    .name = "qcom-mdss-intf",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, QcomMdssIntf),
        VMSTATE_UINT32(frames, QcomMdssIntf),
        VMSTATE_INT64(frame_start, QcomMdssIntf),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_mdss_reg_dma = {
    .name = "qcom-mdss-reg-dma",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(addr, QcomMdssRegDmaQueue,
                             QCOM_MDSS_REG_DMA_DEPTH),
        VMSTATE_UINT32_ARRAY(cmd, QcomMdssRegDmaQueue,
                             QCOM_MDSS_REG_DMA_DEPTH),
        VMSTATE_UINT32(used, QcomMdssRegDmaQueue),
        VMSTATE_END_OF_LIST()
    },
};

static int mdss_post_load(void *opaque, int version_id)
{
    QcomMdssState *s = opaque;

    for (int i = 0; i < ARRAY_SIZE(s->reg_dma); i++) {
        if (s->reg_dma[i].used > QCOM_MDSS_REG_DMA_DEPTH) {
            return -EINVAL;
        }
    }
    s->redraw = true;
    return 0;
}

static const VMStateDescription vmstate_mdss = {
    .name = TYPE_QCOM_MDSS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = mdss_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32_ARRAY(regs, QcomMdssState, QCOM_MDSS_MMIO_SIZE / 4),
        VMSTATE_STRUCT_ARRAY(intf, QcomMdssState, QCOM_MDSS_NUM_INTF, 1,
                             vmstate_mdss_intf, QcomMdssIntf),
        VMSTATE_STRUCT_ARRAY(reg_dma, QcomMdssState,
                             QCOM_MDSS_NUM_REG_DMA * QCOM_MDSS_NUM_CTL * 2, 1,
                             vmstate_mdss_reg_dma, QcomMdssRegDmaQueue),
        VMSTATE_END_OF_LIST()
    },
};

static const Property mdss_properties[] = {
    DEFINE_PROP_LINK("dma", QcomMdssState, dma_mr, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT32("version", QcomMdssState, version, 0x90010000),
    DEFINE_PROP_UINT32("dsi-version", QcomMdssState, dsi_version, 0x20070000),
    /* How far to turn the image clockwise, as panels can be on their side */
    DEFINE_PROP_UINT32("rotation", QcomMdssState, rotation, 0),
    /* Without a panel, there is no console */
    DEFINE_PROP_BOOL("panel", QcomMdssState, panel, true),
};

static void mdss_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm mobile display subsystem";
    dc->realize = mdss_realize;
    dc->unrealize = mdss_unrealize;
    dc->vmsd = &vmstate_mdss;
    device_class_set_legacy_reset(dc, mdss_reset);
    device_class_set_props(dc, mdss_properties);
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

static const TypeInfo mdss_types[] = {
    {
        .name = TYPE_QCOM_MDSS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomMdssState),
        .instance_init = mdss_init,
        .class_init = mdss_class_init,
    },
};
DEFINE_TYPES(mdss_types)
