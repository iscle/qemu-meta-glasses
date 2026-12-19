/*
 * Qualcomm SHRM, the microcontroller of the DRAM subsystem
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_SHRM_H
#define HW_MISC_QCOM_SHRM_H

#include "hw/core/sysbus.h"
#include "hw/misc/rv32_core.h"
#include "qom/object.h"

#define TYPE_QCOM_SHRM "qcom-shrm"
OBJECT_DECLARE_SIMPLE_TYPE(QcomShrmState, QCOM_SHRM)

#define SHRM_NUM_IRQS           32
#define SHRM_PERIPH_SIZE        0x40000
/* Interrupt inputs */
#define SHRM_IRQ_IPI            25
#define SHRM_IRQ_HW             26

struct QcomShrmState {
    SysBusDevice parent_obj;

    /* Address space of the core */
    MemoryRegion container;
    AddressSpace as;
    MemoryRegion system_alias;
    MemoryRegion code_alias;
    MemoryRegion data_alias;
    MemoryRegion periph_alias;
    MemoryRegion clint;
    MemoryRegion clic;
    MemoryRegion periph;

    RV32Core core;
    QEMUTimer *timer;           /* runs the core */
    QEMUTimer *mtimer;          /* wakes it up for the timer interrupt */
    qemu_irq wfi_out;
    uint32_t periph_regs[SHRM_PERIPH_SIZE / 4];

    uint32_t irq_level;
    uint64_t mtimecmp;
    uint32_t mtvt;
    uint32_t msip;
    uint8_t level;              /* current interrupt level */
    uint8_t clic_cfg;
    uint8_t clic_ip[SHRM_NUM_IRQS];
    uint8_t clic_ie[SHRM_NUM_IRQS];
    uint8_t clic_ctl[SHRM_NUM_IRQS];
    bool running;

    /* Links and properties */
    MemoryRegion *memory;
    MemoryRegion *code;
    MemoryRegion *data;
    uint32_t freq_hz;
};

/* Set the message which comes with SHRM_IRQ_IPI */
void qcom_shrm_set_message(QcomShrmState *s, uint32_t message);

#endif
