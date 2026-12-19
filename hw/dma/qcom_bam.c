/*
 * Qualcomm bus access manager (BAM), a DMA controller for one peripheral
 *
 * Each pipe moves data in one direction between memory and the peripheral. It
 * has a ring of descriptors in memory. Command descriptors don't have data but
 * register accesses to the peripheral, so that an operation and its data can
 * be queued together.
 *
 * The registers are those of the generation 1.7, see also bam_dma.c of Linux.
 *
 * Not implemented: the mode between two BAMs and timers. Any execution
 * environment can access any pipe.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/dma/qcom_bam.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "trace.h"

#define BAM_CTRL                0x00000
#define   CTRL_SW_RST           BIT(0)
#define   CTRL_EN               BIT(1)
#define BAM_DESC_CNT_TRSHLD     0x00008
#define BAM_IRQ_STTS            0x00014
#define BAM_IRQ_CLR             0x00018
#define BAM_IRQ_EN              0x0001c
#define   IRQ_ERROR             BIT(2)
#define BAM_CNFG_BITS           0x0007c
#define BAM_REVISION            0x01000
#define   REVISION              0x27
#define   REVISION_EES_SHIFT    8
#define   REVISION_SECURED      BIT(16)
#define   REVISION_CMD_DESC     BIT(23)
#define BAM_NUM_PIPES           0x01008
#define   NUM_PIPES_36BIT       BIT(14)
#define BAM_TRUST               0x02000
#define BAM_P_TRUST(p)          (0x02020 + (p) * 4)
#define   TRUST_EE(v)           extract32(v, 0, 3)
#define BAM_EE(n)               (0x03000 + (n) * 0x1000)
#define   EE_IRQ_SRCS           0x00
#define   EE_IRQ_SRCS_MSK       0x04
#define   EE_IRQ_SRCS_UNMASKED  0x08
#define   EE_PIPE_ATTR          0x0c
#define   EE_LEGACY_OFFSET      0x10    /* same for the default environment */
#define     EE_BAM_BIT          BIT(31)
#define BAM_P(p)                (0x13000 + (p) * 0x1000)
#define   P_CTRL                0x000
#define     P_CTRL_EN           BIT(1)
#define     P_CTRL_PRODUCER     BIT(3)
#define     P_CTRL_SYS_MODE     BIT(5)
#define     P_CTRL_LOCK_GROUP(v) extract32(v, 16, 5)
#define   P_RST                 0x004
#define   P_HALT                0x008
#define   P_IRQ_STTS            0x010
#define   P_IRQ_CLR             0x014
#define   P_IRQ_EN              0x018
#define     P_IRQ_PRCSD_DESC    BIT(0)
#define     P_IRQ_OUT_OF_DESC   BIT(3)
#define     P_IRQ_ERR           BIT(4)
#define     P_IRQ_TRNSFR_END    BIT(5)
#define   P_SW_OFSTS            0x800
#define   P_EVNT_REG            0x818
#define   P_DESC_FIFO_ADDR      0x81c
#define   P_FIFO_SIZES          0x820
#define   P_DATA_FIFO_ADDR      0x824
#define   P_EVNT_GEN_TRSHLD     0x828
#define   P_EVNT_DEST_ADDR      0x82c
#define   P_DESC_FIFO_ADDR_MSB  0x914

#define BAM_SIZE(pipes)         BAM_P(pipes)

typedef struct QEMU_PACKED BamDesc {
    uint32_t addr;
    uint16_t size;
    uint16_t flags;
} BamDesc;

/* The lowest bits of the flags are bits 35:32 of the address */
#define DESC_ADDR_MSB(v)        extract32(v, 0, 4)
#define DESC_INT                BIT(15)
#define DESC_EOT                BIT(14)
#define DESC_CMD                BIT(11)
#define DESC_LOCK               BIT(10)
#define DESC_UNLOCK             BIT(9)

typedef struct QEMU_PACKED BamCommand {
    uint32_t cmd_and_addr;
    uint32_t data;
    uint32_t mask;
    uint32_t reserved;
} BamCommand;

#define COMMAND_WRITE           0
#define COMMAND_READ            1

void qcom_bam_set_peripheral(QcomBamState *s, const QcomBamPeripheral *ops,
                             void *opaque)
{
    s->ops = ops;
    s->opaque = opaque;
}

static uint32_t bam_irq_sources(QcomBamState *s, unsigned ee)
{
    uint32_t sources = s->irq_status & s->irq_enable ? EE_BAM_BIT : 0;

    for (unsigned i = 0; i < s->num_pipes; i++) {
        QcomBamPipe *p = &s->pipe[i];

        if (TRUST_EE(p->trust) == ee && (p->irq_status & p->irq_enable)) {
            sources |= BIT(i);
        }
    }
    return sources;
}

static void bam_update_irqs(QcomBamState *s)
{
    for (unsigned ee = 0; ee < QCOM_BAM_NUM_EES; ee++) {
        qemu_set_irq(s->irq[ee],
                     (bam_irq_sources(s, ee) & s->irq_mask[ee]) != 0);
    }
}

static void bam_bus_error(QcomBamState *s, unsigned pipe, uint64_t addr)
{
    qemu_log_mask(LOG_GUEST_ERROR, "%s: pipe %u: no access to 0x%" PRIx64 "\n",
                  object_get_canonical_path_component(OBJECT(s)), pipe, addr);
    s->irq_status |= IRQ_ERROR;
    s->pipe[pipe].irq_status |= P_IRQ_ERR;
    s->pipe[pipe].ctrl &= ~P_CTRL_EN;
}

static void pipe_reset(QcomBamPipe *p)
{
    p->read_ofst = 0;
    p->write_ofst = 0;
    p->done = 0;
    p->in_progress = false;
    p->irq_status = 0;
}

/* Pipes of each execution environment have their own view of memory */
static AddressSpace *pipe_as(QcomBamState *s, unsigned pipe)
{
    return &s->dma_as[TRUST_EE(s->pipe[pipe].trust) % QCOM_BAM_NUM_EES];
}

static uint64_t pipe_desc_addr(QcomBamPipe *p)
{
    return deposit64(p->fifo_addr, 32, 4, p->fifo_addr_msb) + p->read_ofst;
}

static uint64_t desc_addr(const BamDesc *desc)
{
    return deposit64(desc->addr, 32, 4, DESC_ADDR_MSB(desc->flags));
}

static unsigned pipe_fifo_size(QcomBamPipe *p)
{
    return extract32(p->fifo_sizes, 0, 16);
}

static bool pipe_ready(QcomBamState *s, unsigned pipe)
{
    QcomBamPipe *p = &s->pipe[pipe];

    return (s->ctrl & CTRL_EN) && (p->ctrl & P_CTRL_EN) && !p->reset &&
           (p->ctrl & P_CTRL_SYS_MODE) && pipe_fifo_size(p) &&
           p->read_ofst != p->write_ofst;
}

static bool pipe_locked_out(QcomBamState *s, unsigned pipe)
{
    return s->lock_owner >= 0 && s->lock_owner != pipe &&
           P_CTRL_LOCK_GROUP(s->pipe[s->lock_owner].ctrl) ==
           P_CTRL_LOCK_GROUP(s->pipe[pipe].ctrl);
}

static bool pipe_load_desc(QcomBamState *s, unsigned pipe, BamDesc *desc)
{
    uint64_t addr = pipe_desc_addr(&s->pipe[pipe]);

    if (address_space_read(pipe_as(s, pipe), addr, MEMTXATTRS_UNSPECIFIED, desc,
                           sizeof(*desc)) != MEMTX_OK) {
        bam_bus_error(s, pipe, addr);
        return false;
    }
    desc->addr = le32_to_cpu(desc->addr);
    desc->size = le16_to_cpu(desc->size);
    desc->flags = le16_to_cpu(desc->flags);
    if (!s->pipe[pipe].in_progress) {
        trace_qcom_bam_desc(pipe, s->pipe[pipe].read_ofst, desc_addr(desc),
                            desc->size, desc->flags);
        s->pipe[pipe].in_progress = true;
    }
    return true;
}

static void pipe_finish_desc(QcomBamState *s, unsigned pipe, uint16_t flags)
{
    QcomBamPipe *p = &s->pipe[pipe];

    p->done = 0;
    p->in_progress = false;
    p->read_ofst = (p->read_ofst + sizeof(BamDesc)) % pipe_fifo_size(p);
    if (flags & DESC_INT) {
        p->irq_status |= P_IRQ_PRCSD_DESC;
    }
    if (flags & DESC_EOT) {
        p->irq_status |= P_IRQ_TRNSFR_END;
    }
    if (p->read_ofst == p->write_ofst) {
        p->irq_status |= P_IRQ_OUT_OF_DESC;
    }
}

static bool pipe_commands(QcomBamState *s, unsigned pipe, const BamDesc *desc)
{
    for (unsigned i = 0; i + sizeof(BamCommand) <= desc->size;
         i += sizeof(BamCommand)) {
        BamCommand c;
        uint32_t addr, value, mask;

        if (address_space_read(pipe_as(s, pipe), desc_addr(desc) + i,
                               MEMTXATTRS_UNSPECIFIED, &c, sizeof(c)) !=
            MEMTX_OK) {
            bam_bus_error(s, pipe, desc_addr(desc) + i);
            return false;
        }
        addr = extract32(le32_to_cpu(c.cmd_and_addr), 0, 24);
        value = le32_to_cpu(c.data);
        mask = le32_to_cpu(c.mask);
        switch (extract32(le32_to_cpu(c.cmd_and_addr), 24, 8)) {
        case COMMAND_WRITE:
            trace_qcom_bam_command(pipe, addr, value, mask);
            if (mask != UINT32_MAX) {
                value = (value & mask) |
                        (s->ops->reg_read(s->opaque, addr) & ~mask);
            }
            s->ops->reg_write(s->opaque, addr, value);
            break;
        case COMMAND_READ:
        {
            uint32_t result = cpu_to_le32(s->ops->reg_read(s->opaque, addr));

            /* The data is the address for the result */
            if (address_space_write(pipe_as(s, pipe), value, MEMTXATTRS_UNSPECIFIED,
                                    &result, sizeof(result)) != MEMTX_OK) {
                bam_bus_error(s, pipe, value);
                return false;
            }
            break;
        }
        default:
            qemu_log_mask(LOG_GUEST_ERROR, "%s: unknown command 0x%x\n",
                          __func__, le32_to_cpu(c.cmd_and_addr));
            break;
        }
    }
    return true;
}

/* Returns whether a descriptor was finished. */
static bool pipe_consume(QcomBamState *s, unsigned pipe)
{
    QcomBamPipe *p = &s->pipe[pipe];
    uint8_t buf[4096];
    BamDesc desc;

    if (!pipe_ready(s, pipe) || pipe_locked_out(s, pipe) ||
        !pipe_load_desc(s, pipe, &desc)) {
        return false;
    }
    if (desc.flags & DESC_LOCK) {
        s->lock_owner = pipe;
    }
    if (desc.flags & DESC_CMD) {
        if (!pipe_commands(s, pipe, &desc)) {
            return false;
        }
        p->done = desc.size;
    }
    while (p->done < desc.size) {
        size_t len = MIN(desc.size - p->done, sizeof(buf));
        size_t taken;

        if (address_space_read(pipe_as(s, pipe), desc_addr(&desc) + p->done,
                               MEMTXATTRS_UNSPECIFIED, buf, len) != MEMTX_OK) {
            bam_bus_error(s, pipe, desc_addr(&desc) + p->done);
            return false;
        }
        taken = s->ops->consume(s->opaque, pipe, buf, len);
        p->done += taken;
        if (taken < len) {
            return false;
        }
    }
    if ((desc.flags & DESC_UNLOCK) && s->lock_owner == pipe) {
        s->lock_owner = -1;
    }
    pipe_finish_desc(s, pipe, desc.flags);
    return true;
}

void qcom_bam_run(QcomBamState *s)
{
    if (s->running) {
        /* The peripheral calls this while it handles a pipe */
        s->run_again = true;
        return;
    }
    s->running = true;
    do {
        s->run_again = false;
        for (unsigned i = 0; i < s->num_pipes; i++) {
            if (s->pipe[i].ctrl & P_CTRL_PRODUCER) {
                continue;
            }
            while (pipe_consume(s, i)) {
                /* Pipes before this one may have waited for it */
                s->run_again = true;
            }
        }
    } while (s->run_again);
    s->running = false;
    bam_update_irqs(s);
}

size_t qcom_bam_produce(QcomBamState *s, unsigned pipe, const uint8_t *data,
                        size_t len, bool end)
{
    QcomBamPipe *p = &s->pipe[pipe];
    size_t pos = 0;

    if (pipe >= s->num_pipes || !(p->ctrl & P_CTRL_PRODUCER)) {
        return 0;
    }
    while (pos < len && pipe_ready(s, pipe)) {
        BamDesc desc;
        size_t n;

        if (!pipe_load_desc(s, pipe, &desc)) {
            break;
        }
        n = MIN(len - pos, desc.size - p->done);
        if (address_space_write(pipe_as(s, pipe), desc_addr(&desc) + p->done,
                                MEMTXATTRS_UNSPECIFIED, data + pos, n) !=
            MEMTX_OK) {
            bam_bus_error(s, pipe, desc_addr(&desc) + p->done);
            break;
        }
        pos += n;
        p->done += n;
        if (p->done == desc.size || (end && pos == len)) {
            BamDesc result = {
                .addr = cpu_to_le32(desc.addr),
                .size = cpu_to_le16(p->done),
            };

            if (end && pos == len) {
                desc.flags |= DESC_EOT;
            }
            result.flags = cpu_to_le16(desc.flags);
            address_space_write(pipe_as(s, pipe), pipe_desc_addr(p),
                                MEMTXATTRS_UNSPECIFIED, &result,
                                sizeof(result));
            pipe_finish_desc(s, pipe, desc.flags);
        }
    }
    bam_update_irqs(s);
    return pos;
}

static void bam_soft_reset(QcomBamState *s)
{
    for (unsigned i = 0; i < s->num_pipes; i++) {
        QcomBamPipe *p = &s->pipe[i];
        uint32_t trust = p->trust;

        memset(p, 0, sizeof(*p));
        p->trust = trust;
    }
    s->irq_status = 0;
    s->irq_enable = 0;
    s->lock_owner = -1;
}

static uint32_t *bam_pipe_reg(QcomBamPipe *p, hwaddr offset)
{
    switch (offset) {
    case P_CTRL:
        return &p->ctrl;
    case P_RST:
        return &p->reset;
    case P_HALT:
        return &p->halt;
    case P_IRQ_EN:
        return &p->irq_enable;
    case P_DESC_FIFO_ADDR:
        return &p->fifo_addr;
    case P_FIFO_SIZES:
        return &p->fifo_sizes;
    case P_DATA_FIFO_ADDR:
        return &p->data_fifo_addr;
    case P_EVNT_GEN_TRSHLD:
        return &p->event_threshold;
    case P_DESC_FIFO_ADDR_MSB:
        return &p->fifo_addr_msb;
    case P_EVNT_DEST_ADDR:
        return &p->event_dest;
    default:
        return NULL;
    }
}

static uint32_t *bam_reg(QcomBamState *s, hwaddr offset)
{
    switch (offset) {
    case BAM_CTRL:
        return &s->ctrl;
    case BAM_DESC_CNT_TRSHLD:
        return &s->desc_threshold;
    case BAM_IRQ_EN:
        return &s->irq_enable;
    case BAM_CNFG_BITS:
        return &s->config;
    case BAM_TRUST:
        return &s->trust;
    }
    if (offset >= BAM_P_TRUST(0) && offset < BAM_P_TRUST(s->num_pipes)) {
        return &s->pipe[(offset - BAM_P_TRUST(0)) / 4].trust;
    }
    if (offset >= BAM_EE(0) && offset < BAM_EE(QCOM_BAM_NUM_EES) &&
        (offset % 0x1000 & ~EE_LEGACY_OFFSET) == EE_IRQ_SRCS_MSK) {
        return &s->irq_mask[(offset - BAM_EE(0)) / 0x1000];
    }
    return NULL;
}

static uint32_t bam_read_ee(QcomBamState *s, unsigned ee, hwaddr offset)
{
    uint32_t value = 0;

    switch (offset) {
    case EE_IRQ_SRCS:
        return bam_irq_sources(s, ee);
    case EE_IRQ_SRCS_UNMASKED:
        return bam_irq_sources(s, ee) & s->irq_mask[ee];
    case EE_PIPE_ATTR:
        for (unsigned i = 0; i < s->num_pipes; i++) {
            if (TRUST_EE(s->pipe[i].trust) == ee) {
                value |= BIT(i);
            }
        }
        return value | (s->ctrl & CTRL_EN ? EE_BAM_BIT : 0);
    default:
        return 0;
    }
}

static uint64_t bam_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomBamState *s = opaque;
    uint32_t *reg;
    uint32_t value = 0;

    if (offset >= BAM_P(0)) {
        QcomBamPipe *p = &s->pipe[(offset - BAM_P(0)) / 0x1000];

        reg = bam_pipe_reg(p, offset % 0x1000);
        if (reg) {
            value = *reg;
        } else if (offset % 0x1000 == P_IRQ_STTS) {
            value = p->irq_status;
        } else if (offset % 0x1000 == P_SW_OFSTS) {
            value = p->read_ofst | p->done << 16;
        } else if (offset % 0x1000 == P_EVNT_REG) {
            value = p->write_ofst;
        }
    } else {
        reg = bam_reg(s, offset);
        if (reg) {
            value = *reg;
        } else if (offset == BAM_IRQ_STTS) {
            value = s->irq_status;
        } else if (offset == BAM_REVISION) {
            value = REVISION | QCOM_BAM_NUM_EES << REVISION_EES_SHIFT |
                    REVISION_SECURED | REVISION_CMD_DESC;
        } else if (offset == BAM_NUM_PIPES) {
            value = s->num_pipes | NUM_PIPES_36BIT;
        } else if (offset >= BAM_EE(0) && offset < BAM_EE(QCOM_BAM_NUM_EES)) {
            value = bam_read_ee(s, (offset - BAM_EE(0)) / 0x1000,
                                offset % 0x1000 & ~EE_LEGACY_OFFSET);
        }
    }
    trace_qcom_bam_read(offset, value);
    return value;
}

static void bam_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomBamState *s = opaque;
    uint32_t *reg;

    trace_qcom_bam_write(offset, value);
    if (offset >= BAM_P(0)) {
        unsigned pipe = (offset - BAM_P(0)) / 0x1000;
        QcomBamPipe *p = &s->pipe[pipe];

        reg = bam_pipe_reg(p, offset % 0x1000);
        if (reg) {
            *reg = value;
        }
        switch (offset % 0x1000) {
        case P_RST:
            if (value & 1) {
                pipe_reset(p);
                if (s->lock_owner == pipe) {
                    s->lock_owner = -1;
                }
            }
            break;
        case P_IRQ_CLR:
            p->irq_status &= ~value;
            break;
        case P_EVNT_REG:
            p->write_ofst = value & ~(sizeof(BamDesc) - 1);
            if (pipe_fifo_size(p)) {
                p->write_ofst %= pipe_fifo_size(p);
            }
            if (p->ctrl & P_CTRL_PRODUCER) {
                s->ops->produce_ready(s->opaque, pipe);
            }
            qcom_bam_run(s);
            break;
        }
    } else {
        reg = bam_reg(s, offset);
        if (reg) {
            *reg = value;
        }
        if (offset == BAM_CTRL && (value & CTRL_SW_RST)) {
            bam_soft_reset(s);
        } else if (offset == BAM_IRQ_CLR) {
            s->irq_status &= ~value;
        }
    }
    bam_update_irqs(s);
}

static const MemoryRegionOps bam_ops = {
    .read = bam_read,
    .write = bam_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void bam_reset(DeviceState *dev)
{
    QcomBamState *s = QCOM_BAM(dev);

    memset(s->pipe, 0, sizeof(s->pipe));
    memset(s->irq_mask, 0, sizeof(s->irq_mask));
    s->ctrl = 0;
    s->desc_threshold = 0;
    s->config = 0;
    s->trust = 0;
    bam_soft_reset(s);
}

static void bam_realize(DeviceState *dev, Error **errp)
{
    QcomBamState *s = QCOM_BAM(dev);

    if (!s->num_pipes || s->num_pipes > QCOM_BAM_MAX_PIPES) {
        error_setg(errp, "invalid number of pipes");
        return;
    }
    if (!s->ops) {
        error_setg(errp, "the BAM has no peripheral");
        return;
    }
    for (unsigned i = 0; i < QCOM_BAM_NUM_EES; i++) {
        address_space_init(&s->dma_as[i],
                           s->dma_mr[i] ? s->dma_mr[i] : get_system_memory(),
                           "qcom-bam");
    }
    memory_region_init_io(&s->iomem, OBJECT(s), &bam_ops, s, TYPE_QCOM_BAM,
                          BAM_SIZE(s->num_pipes));
    sysbus_init_mmio(SYS_BUS_DEVICE(s), &s->iomem);
    for (unsigned i = 0; i < QCOM_BAM_NUM_EES; i++) {
        sysbus_init_irq(SYS_BUS_DEVICE(s), &s->irq[i]);
    }
}

static const VMStateDescription vmstate_bam_pipe = {
    .name = TYPE_QCOM_BAM "/pipe",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, QcomBamPipe),
        VMSTATE_UINT32(reset, QcomBamPipe),
        VMSTATE_UINT32(halt, QcomBamPipe),
        VMSTATE_UINT32(irq_status, QcomBamPipe),
        VMSTATE_UINT32(irq_enable, QcomBamPipe),
        VMSTATE_UINT32(trust, QcomBamPipe),
        VMSTATE_UINT32(fifo_addr, QcomBamPipe),
        VMSTATE_UINT32(fifo_addr_msb, QcomBamPipe),
        VMSTATE_UINT32(fifo_sizes, QcomBamPipe),
        VMSTATE_UINT32(data_fifo_addr, QcomBamPipe),
        VMSTATE_UINT32(event_threshold, QcomBamPipe),
        VMSTATE_UINT32(event_dest, QcomBamPipe),
        VMSTATE_UINT16(read_ofst, QcomBamPipe),
        VMSTATE_UINT16(write_ofst, QcomBamPipe),
        VMSTATE_UINT16(done, QcomBamPipe),
        VMSTATE_BOOL(in_progress, QcomBamPipe),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_bam = {
    .name = TYPE_QCOM_BAM,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(ctrl, QcomBamState),
        VMSTATE_UINT32(desc_threshold, QcomBamState),
        VMSTATE_UINT32(irq_status, QcomBamState),
        VMSTATE_UINT32(irq_enable, QcomBamState),
        VMSTATE_UINT32(config, QcomBamState),
        VMSTATE_UINT32(trust, QcomBamState),
        VMSTATE_UINT32_ARRAY(irq_mask, QcomBamState, QCOM_BAM_NUM_EES),
        VMSTATE_STRUCT_ARRAY(pipe, QcomBamState, QCOM_BAM_MAX_PIPES, 1,
                             vmstate_bam_pipe, QcomBamPipe),
        VMSTATE_INT32(lock_owner, QcomBamState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property bam_properties[] = {
    DEFINE_PROP_UINT32("num-pipes", QcomBamState, num_pipes, 0),
    /* Memory, as the pipes of each execution environment see it */
    DEFINE_PROP_LINK("dma0", QcomBamState, dma_mr[0], TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("dma1", QcomBamState, dma_mr[1], TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("dma2", QcomBamState, dma_mr[2], TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("dma3", QcomBamState, dma_mr[3], TYPE_MEMORY_REGION,
                     MemoryRegion *),
};

static void bam_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm BAM DMA controller";
    dc->realize = bam_realize;
    dc->vmsd = &vmstate_bam;
    /* Belongs to a peripheral */
    dc->user_creatable = false;
    device_class_set_legacy_reset(dc, bam_reset);
    device_class_set_props(dc, bam_properties);
}

static const TypeInfo bam_types[] = {
    {
        .name = TYPE_QCOM_BAM,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomBamState),
        .class_init = bam_class_init,
    },
};
DEFINE_TYPES(bam_types)
