/*
 * Qualcomm mobile display subsystem (MDSS)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_DISPLAY_QCOM_MDSS_H
#define HW_DISPLAY_QCOM_MDSS_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_MDSS "qcom-mdss"
OBJECT_DECLARE_SIMPLE_TYPE(QcomMdssState, QCOM_MDSS)

/* Up to the clock controller, which is a device of its own */
#define QCOM_MDSS_MMIO_SIZE     0x100000
#define QCOM_MDSS_NUM_INTF      4
#define QCOM_MDSS_NUM_CTL       6
#define QCOM_MDSS_NUM_DSI       2
#define QCOM_MDSS_NUM_REG_DMA   2
/* Assumed */
#define QCOM_MDSS_REG_DMA_DEPTH 32

typedef struct QcomMdssIntf {
    QcomMdssState *mdss;
    QEMUTimer *timer;
    uint32_t frames;
    int64_t frame_start;
} QcomMdssIntf;

/* Buffers which wait for the trigger */
typedef struct QcomMdssRegDmaQueue {
    uint32_t addr[QCOM_MDSS_REG_DMA_DEPTH];
    uint32_t cmd[QCOM_MDSS_REG_DMA_DEPTH];
    uint32_t used;
} QcomMdssRegDmaQueue;

struct QcomMdssState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion *dma_mr;
    AddressSpace dma_as;
    qemu_irq irq;
    QemuConsole *con;
    bool redraw;

    uint32_t regs[QCOM_MDSS_MMIO_SIZE / 4];
    QcomMdssIntf intf[QCOM_MDSS_NUM_INTF];
    QcomMdssRegDmaQueue reg_dma[QCOM_MDSS_NUM_REG_DMA * QCOM_MDSS_NUM_CTL * 2];

    uint32_t version;
    uint32_t dsi_version;
    uint32_t rotation;          /* of the console's image, in degrees */
    bool panel;
};

#endif
