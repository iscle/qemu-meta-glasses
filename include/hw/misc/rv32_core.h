/*
 * Small RV32IMC interpreter for microcontrollers inside devices
 *
 * QEMU cannot mix CPU architectures in one machine. Firmware for auxiliary
 * RISC-V cores is simple enough to be run by the device model instead.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_RV32_CORE_H
#define HW_MISC_RV32_CORE_H

#include "qemu/timer.h"
#include "system/memory.h"
#include "system/memory_cached.h"
#include "migration/vmstate.h"

typedef struct RV32Core RV32Core;

enum {
    RV32_EXCP_INSN_FAULT = 1,
    RV32_EXCP_ILLEGAL = 2,
    RV32_EXCP_BREAKPOINT = 3,
    RV32_EXCP_LOAD_FAULT = 5,
    RV32_EXCP_STORE_FAULT = 7,
    RV32_EXCP_ECALL_M = 11,
};

enum {
    RV32_CSR_MSTATUS = 0x300,
    RV32_CSR_MISA = 0x301,
    RV32_CSR_MIE = 0x304,
    RV32_CSR_MTVEC = 0x305,
    RV32_CSR_MSCRATCH = 0x340,
    RV32_CSR_MEPC = 0x341,
    RV32_CSR_MCAUSE = 0x342,
    RV32_CSR_MTVAL = 0x343,
    RV32_CSR_MIP = 0x344,
    RV32_CSR_MCYCLE = 0xb00,
    RV32_CSR_MINSTRET = 0xb02,
    RV32_CSR_MCYCLEH = 0xb80,
    RV32_CSR_MINSTRETH = 0xb82,
    RV32_CSR_MHARTID = 0xf14,
};

#define RV32_MSTATUS_MIE        BIT(3)
#define RV32_MSTATUS_MPIE       BIT(7)
#define RV32_MSTATUS_MPP        (3 << 11)
#define RV32_MCAUSE_INT         BIT(31)

typedef struct RV32CoreOps {
    /* CSRs the core does not know; return false if there is none */
    bool (*csr_read)(RV32Core *core, unsigned csr, uint32_t *value);
    bool (*csr_write)(RV32Core *core, unsigned csr, uint32_t value);
    /* Take an interrupt if one is due; called between instructions */
    void (*check_irq)(RV32Core *core);
    /* Address of the handler, if it doesn't only depend on mtvec; optional */
    uint32_t (*exception_vector)(RV32Core *core, uint32_t cause);
    /* After the core's part of mret */
    void (*mret)(RV32Core *core);
} RV32CoreOps;

struct RV32Core {
    const RV32CoreOps *ops;
    void *opaque;
    AddressSpace *as;
    const char *name;
    uint32_t freq_hz;

    uint32_t x[32];
    uint32_t pc;
    uint32_t mstatus;
    uint32_t mie;
    uint32_t mtvec;
    uint32_t mscratch;
    uint32_t mepc;
    uint32_t mcause;
    uint32_t mtval;
    uint64_t instret;
    int64_t last_run;           /* virtual time which it has run up to */
    bool wfi;
    /* Set when an interrupt source changed, to have check_irq() called */
    bool irq_check;

    /* Host mapping of the page instructions are fetched from */
    MemoryRegionCache fetch_cache;
    uint32_t fetch_base;
    bool fetch_valid;
};

void rv32_core_reset(RV32Core *core, uint32_t pc);
/*
 * A core runs in slices of virtual time, from a timer of the device.
 * rv32_core_kick() starts this if the timer isn't running, and rv32_core_run()
 * runs the core for the time since the last slice, or until it waits for an
 * interrupt.
 */
#define RV32_SLICE_NS           20000

void rv32_core_kick(RV32Core *core, QEMUTimer *timer);
void rv32_core_run(RV32Core *core);
/* Raise a synchronous exception at the current instruction */
void rv32_core_exception(RV32Core *core, uint32_t cause, uint32_t tval);

extern const VMStateDescription vmstate_rv32_core;

#endif
