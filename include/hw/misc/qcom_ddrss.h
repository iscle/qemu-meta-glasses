/*
 * Qualcomm DRAM subsystem (SAR2130P)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_DDRSS_H
#define HW_MISC_QCOM_DDRSS_H

#include "hw/core/sysbus.h"
#include "hw/misc/qcom_shrm.h"
#include "qom/object.h"

#define TYPE_QCOM_DDRSS "qcom-ddrss"
OBJECT_DECLARE_SIMPLE_TYPE(QcomDdrssState, QCOM_DDRSS)

#define DDRSS_NUM_RANKS         2

/* MMIO regions, in this order */
enum {
    DDRSS_CTL,          /* clock and power control, SHRM registers */
    DDRSS_PHY,
    DDRSS_MC,
    DDRSS_LLCC,
    DDRSS_NUM_BLOCKS,
};

#define DDRSS_CTL_SIZE          0x40000
#define DDRSS_PHY_SIZE          0x40000
#define DDRSS_MC_SIZE           0x30000
#define DDRSS_LLCC_SIZE         0x300000

typedef struct QcomDdrssBlock {
    MemoryRegion iomem;
    uint32_t *regs;
    uint32_t size;
} QcomDdrssBlock;

struct QcomDdrssState {
    SysBusDevice parent_obj;

    QcomDdrssBlock block[DDRSS_NUM_BLOCKS];

    /* LPDDR mode registers, the same in all channels */
    uint8_t mr[DDRSS_NUM_RANKS][256];
    /* Power state of the LLCC data RAM slices, two bits each */
    uint64_t llcc_ram_on;
    /* Power of data and tag RAMs for each way of the cache, and other RAMs */
    uint32_t llcc_data_on;
    uint32_t llcc_tag_on;
    uint32_t llcc_tag_other_on;
    bool llcc_clean_done;

    QcomShrmState shrm;
    qemu_irq shrm_run;
    qemu_irq shrm_msg_irq;
    bool shrm_wfi;

    uint32_t clock_ps;          /* period of the DRAM clock */
    uint8_t clock_div;

    /* Data lines with bad timing, and the DRAM as seen through them */
    uint16_t read_errors;
    uint16_t write_errors;
    MemoryRegion bad_dram;
    QEMUTimer *eyes_timer;

    /* Properties */
    MemoryRegion *dram;
    uint64_t dram_base;
};

#endif
