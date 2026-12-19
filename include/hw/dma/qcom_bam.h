/*
 * Qualcomm bus access manager (BAM), a DMA controller for one peripheral
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_DMA_QCOM_BAM_H
#define HW_DMA_QCOM_BAM_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_BAM "qcom-bam"
OBJECT_DECLARE_SIMPLE_TYPE(QcomBamState, QCOM_BAM)

#define QCOM_BAM_MAX_PIPES      31
#define QCOM_BAM_NUM_EES        4

typedef struct QcomBamPipe {
    uint32_t ctrl;
    uint32_t reset;
    uint32_t halt;
    uint32_t irq_status;
    uint32_t irq_enable;
    uint32_t trust;
    uint32_t fifo_addr;
    uint32_t fifo_addr_msb;
    uint32_t fifo_sizes;
    uint32_t data_fifo_addr;
    uint32_t event_threshold;
    uint32_t event_dest;
    uint16_t read_ofst;         /* of the descriptor being processed */
    uint16_t write_ofst;
    uint16_t done;              /* bytes of the descriptor, when in progress */
    bool in_progress;
} QcomBamPipe;

/* What the peripheral behind the pipes does */
typedef struct QcomBamPeripheral {
    /*
     * Data from memory arrives. Returns how much of it was taken; the rest is
     * offered again after qcom_bam_run().
     */
    size_t (*consume)(void *opaque, unsigned pipe, const uint8_t *data,
                      size_t len);
    /* There are new descriptors for data to memory. */
    void (*produce_ready)(void *opaque, unsigned pipe);
    /* Register accesses by command descriptors; @addr has 24 bits. */
    uint32_t (*reg_read)(void *opaque, uint32_t addr);
    void (*reg_write)(void *opaque, uint32_t addr, uint32_t value);
} QcomBamPeripheral;

struct QcomBamState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion *dma_mr[QCOM_BAM_NUM_EES];
    AddressSpace dma_as[QCOM_BAM_NUM_EES];
    qemu_irq irq[QCOM_BAM_NUM_EES];

    const QcomBamPeripheral *ops;
    void *opaque;

    uint32_t num_pipes;

    uint32_t ctrl;
    uint32_t desc_threshold;
    uint32_t irq_status;
    uint32_t irq_enable;
    uint32_t config;
    uint32_t trust;
    uint32_t irq_mask[QCOM_BAM_NUM_EES];
    QcomBamPipe pipe[QCOM_BAM_MAX_PIPES];
    /* The pipe that locked the others of its group out, or -1 */
    int32_t lock_owner;

    bool running;
    bool run_again;
};

void qcom_bam_set_peripheral(QcomBamState *s, const QcomBamPeripheral *ops,
                             void *opaque);

/* Let the pipes go on that the peripheral took no data from before. */
void qcom_bam_run(QcomBamState *s);

/*
 * Write data of the peripheral to memory. @end closes the last descriptor even
 * if it isn't full. Returns how much there were descriptors for.
 */
size_t qcom_bam_produce(QcomBamState *s, unsigned pipe, const uint8_t *data,
                        size_t len, bool end);

#endif
