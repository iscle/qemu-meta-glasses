/*
 * Qualcomm clock controller (GCC, DISPCC, GPUCC, ...)
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_CLKCTL_H
#define HW_MISC_QCOM_CLKCTL_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define TYPE_QCOM_CLKCTL "qcom-clkctl"
OBJECT_DECLARE_SIMPLE_TYPE(QcomClkCtlState, QCOM_CLKCTL)

typedef enum QcomClkType {
    QCOM_CLK_PLL,       /* reg: PLL_MODE */
    QCOM_CLK_RCG,       /* reg: CMD_RCGR */
    QCOM_CLK_BRANCH,    /* reg: CBCR */
    QCOM_CLK_GDSC,      /* reg: GDSCR, vote_mask: turns it off as well */
    QCOM_CLK_GDSC_ACK,  /* reg: bit 0 follows the power domain at vote_reg */
    QCOM_CLK_GDSC_HW_CTRL, /* the same, but bit 31 */
    QCOM_CLK_POWER_VOTE, /* reg: bit 0 asks for power, bit 31 reports it */
    QCOM_CLK_ACD_STATUS, /* reg: writes done, vote_reg: write control */
} QcomClkType;

typedef struct QcomClkEntry {
    QcomClkType type;
    uint32_t reg;
    uint32_t opmode;    /* offset of PLL_OPMODE from PLL_MODE */
    uint32_t vote_reg;  /* shared enable register, if vote_mask is set */
    uint32_t vote_mask;
} QcomClkEntry;

struct QcomClkCtlState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    char *name;
    uint32_t size;
    uint32_t *regs;
    const QcomClkEntry *clks;
    size_t num_clks;
    GHashTable *index;  /* register offset -> QcomClkEntry */
    qemu_irq *power_off; /* of each entry: the power domain is off */
};

DeviceState *qcom_clkctl_create(Object *parent, const char *name, hwaddr base,
                                uint32_t size, const QcomClkEntry *clks,
                                size_t num_clks);

/* Connect a line which is high while the power domain at @reg is off */
void qcom_clkctl_connect_power_off(DeviceState *dev, uint32_t reg,
                                   qemu_irq irq);

#endif
