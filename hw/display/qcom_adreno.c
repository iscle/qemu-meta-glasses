/*
 * Qualcomm Adreno 600 series GPU
 *
 * This is the variant with a GPU management unit (GMU): a Cortex-M3, which
 * controls the power of the GPU, and in newer drivers schedules its work. The
 * operating system loads its firmware and talks to it with queues in memory.
 * The GMU executes that firmware here.
 *
 * Registers are named as in Linux (drivers/gpu/drm/msm/registers/adreno),
 * with their numbers. Those without a function keep what is written to them.
 * What is not known to Linux was taken from the use by the GMU firmware. The
 * command processor is in qcom_adreno_cp.c.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/bitops.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "qemu/main-loop.h"
#include "qemu/module.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "hw/core/cpu.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "migration/vmstate.h"
#include "system/address-spaces.h"
#include "target/arm/arm-powerctl.h"
#include "target/arm/cpu.h"
#include "qcom_adreno_internal.h"
#include "trace.h"

/* Memory map of the GMU; the rest is behind the SMMU */
#define GMU_ITCM                0x00000000
#define GMU_DTCM                0x10004000

static const hwaddr gmu_windows[] = { 0x18000000, 0x44000000 };

/* Interrupt lines of the GMU */
#define GMU_IRQ_TIMER(n)        (n)
#define GMU_IRQ_LIMITS          0x11
#define GMU_IRQ_WATCHDOG        0x1e
#define GMU_IRQ_GPU(n)          (0x21 + (n))    /* n = 1, 2 */
#define GMU_IRQ_HOST(n)         (0x24 + (n))

#define XO_HZ                   19200000

/* Registers of the GPU proper */
enum {
    RBBM_GBIF_HALT              = 0x00016,
    RBBM_GBIF_HALT_ACK          = 0x00017,
    RBBM_INT_CLEAR_CMD          = 0x00037,
    RBBM_INT_0_MASK             = 0x00038,
    /* Two more sets of enable bits, for the GMU */
    RBBM_INT_1_MASK             = 0x0003a,
    RBBM_INT_2_MASK             = 0x0003b,
    RBBM_INT_0_STATUS           = 0x00201,
    RBBM_INT_1_STATUS           = 0x00203,
    RBBM_INT_2_STATUS           = 0x00204,
    RBBM_STATUS                 = 0x00210,
    RBBM_PERFCTR_SRAM_INIT_CMD  = 0x0050e,
    RBBM_PERFCTR_SRAM_INIT_STATUS = 0x0050f,
    RBBM_PERFCTR_FLUSH_HOST_CMD = 0x00510,
    RBBM_PERFCTR_FLUSH_HOST_STATUS = 0x00511,
    CP_ALWAYS_ON_COUNTER        = 0x00980,
    GBIF_HALT                   = 0x03c45,
    GBIF_HALT_ACK               = 0x03c46,
};

/* Registers of the GMU */
enum {
    GMU_CM3_ITCM                = 0x1b400,
    GMU_CM3_DTCM                = 0x1c400,
    GMU_BUS_FLUSH               = 0x1f402,
    GMU_ICACHE_INVALIDATE       = 0x1f404,
    GMU_DCACHE_INVALIDATE       = 0x1f405,
    GMU_BUS_FLUSH_STATUS        = 0x1f403,
    GMU_ICACHE_STATUS           = 0x1f409,
    GMU_DCACHE_STATUS           = 0x1f40a,
    GMU_CM3_SYSRESET            = 0x1f800,
    GMU_CM3_FW_INIT_RESULT      = 0x1f81c,
    GMU_WDOG_RESET              = 0x1f811,
    GMU_WDOG_CLEAR              = 0x1f812,
    GMU_WDOG_CTRL               = 0x1f813,
    GMU_WDOG_BARK_TIME          = 0x1f816,
    GMU_WDOG_BITE_TIME          = 0x1f817,
    GMU_TIMER_0                 = 0x1f824,
    GMU_TIMER_3                 = 0x1f827,
    GMU_ALWAYS_ON_COUNTER_L     = 0x1f888,
    GMU_ALWAYS_ON_COUNTER_H     = 0x1f889,
    GMU_SPTPRAC_PWR_CLK_STATUS  = 0x1f8d0,
    GMU_GMU2HOST_INTR_SET       = 0x1f990,
    GMU_GMU2HOST_INTR_CLR       = 0x1f991,
    GMU_GMU2HOST_INTR_INFO      = 0x1f992,
    GMU_GMU2HOST_INTR_MASK      = 0x1f993,
    GMU_HOST2GMU_INTR_SET       = 0x1f994,
    GMU_HOST2GMU_INTR_CLR       = 0x1f995,
    GMU_HOST2GMU_INTR_RAW_INFO  = 0x1f996,
    GMU_HOST2GMU_INTR_EN_0      = 0x1f997,
    GMU_HOST2GMU_INTR_EN_3      = 0x1f99a,
    GMU_HOST2GMU_INTR_INFO_0    = 0x1f99b,
    GMU_HOST2GMU_INTR_INFO_3    = 0x1f99e,
    GMU_AO_HOST_INTERRUPT_CLR   = 0x23b04,
    GMU_AO_HOST_INTERRUPT_STATUS = 0x23b05,
    GMU_AO_HOST_INTERRUPT_MASK  = 0x23b06,
    GMU_RSCC_CONTROL_REQ        = 0x23b07,
    GMU_RSCC_CONTROL_ACK        = 0x23b08,
    GMU_AO_GPU_CX_BUSY_STATUS   = 0x23b0c,
    GMU_AO_AHB_FENCE_CTRL       = 0x23b10,
    GMU_AHB_FENCE_STATUS        = 0x23b13,
    GMU_AHB_FENCE_STATUS_CLR    = 0x23b14,
    GMU_RBBM_INT_UNMASKED_STATUS = 0x23b15,
    /*
     * Power limits, named after what the firmware of the GMU does: it asks
     * for an interrupt, whose handler withdraws the request and reads how far
     * to throttle the GPU. 0 is not at all.
     */
    GMU_LIMITS_REQUEST          = 0x20000,
    GMU_LIMITS_LEVEL            = 0x20004,
};

#define WDOG_CTRL_ENABLE        BIT(0)
#define WDOG_CTRL_UNMASKED      BIT(1)
#define AO_HOST_WDOG_BITE       BIT(0)

#define TIMER_ENABLE            BIT(31)
#define TIMER_COUNT             0x00ffffff

#define RSCC_REQ_SLEEP          BIT(0)
#define RSCC_REQ_WAKE           BIT(1)

#define PWR_STATUS_GX_OFF       BIT(6)
#define PWR_STATUS_GX_CLK_OFF   BIT(7)

/* In RBBM_STATUS and in GMU_AO_GPU_CX_BUSY_STATUS */
#define GPU_BUSY_IGN_AHB        BIT(23)

#define FENCE_STATUS_DONE       BIT(4)

/* Power domain of the GPU core, in the clock controller */
#define GX_GDSCR                0x9905c
#define   GDSCR_PWR_ON          BIT(31)

/*
 * Adaptive clock distribution: it stretches the clock of the GPU when the
 * voltage drops. The firmware calibrates its oscillator, which has the period
 * set with a code, with a counter. Another calibration reads how many stages
 * of a delay line the clock passes. The registers have no public description.
 */
enum {
    ACD_DCO                     = 0x99808 / 4,
    ACD_COUNTER                 = 0x9980c / 4,
    ACD_STATUS_SELECT           = 0x99848 / 4,
    ACD_STATUS                  = 0x99898 / 4,
    /* Voltage controller (CPR) in the same power domain */
    CPR_STATUS                  = 0x9a708 / 4,
};

#define ACD_COUNTER_START       BIT(24)

/* Numbers of the status words */
#define ACD_STATUS_COUNTER      3       /* Bit 24: busy */
#define ACD_STATUS_COUNT        4
#define ACD_STATUS_DELAY        5

/* Plausible times, the real ones are not known */
#define ACD_DCO_MIN_PS          4000
#define ACD_DCO_STEP_PS         40
/* 8 coarse and 32 fine stages, and half of one */
#define ACD_DELAY_VALUE         0x08200303

#define CPR_STATUS_DONE         BIT(2)

static void adreno_update_irqs(QcomAdrenoState *s)
{
    uint32_t *r = s->regs;
    uint32_t raw = r[GMU_RBBM_INT_UNMASKED_STATUS];
    DeviceState *gmu = DEVICE(s);

    r[RBBM_INT_0_STATUS] = raw & r[RBBM_INT_0_MASK];
    r[RBBM_INT_1_STATUS] = raw & r[RBBM_INT_1_MASK];
    r[RBBM_INT_2_STATUS] = raw & r[RBBM_INT_2_MASK];
    qemu_set_irq(s->irq, !!r[RBBM_INT_0_STATUS]);
    qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_GPU(1)),
                 !!r[RBBM_INT_1_STATUS]);
    qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_GPU(2)),
                 !!r[RBBM_INT_2_STATUS]);

    for (int i = 0; i < 4; i++) {
        r[GMU_HOST2GMU_INTR_INFO_0 + i] = r[GMU_HOST2GMU_INTR_RAW_INFO] &
                                          r[GMU_HOST2GMU_INTR_EN_0 + i];
        qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_HOST(i)),
                     !!r[GMU_HOST2GMU_INTR_INFO_0 + i]);
    }
    qemu_set_irq(s->hfi_irq, !!(r[GMU_GMU2HOST_INTR_INFO] &
                                ~r[GMU_GMU2HOST_INTR_MASK]));
    qemu_set_irq(s->gmu_irq, !!(r[GMU_AO_HOST_INTERRUPT_STATUS] &
                                ~r[GMU_AO_HOST_INTERRUPT_MASK]));

    for (int i = 0; i < QCOM_ADRENO_NUM_TIMERS; i++) {
        qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_TIMER(i)),
                     s->timer[i].expired);
    }
    qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_LIMITS),
                 r[GMU_LIMITS_REQUEST] & 1);
    qemu_set_irq(qdev_get_gpio_in(gmu, GMU_IRQ_WATCHDOG),
                 s->watchdog_expired &&
                 (r[GMU_WDOG_CTRL] & WDOG_CTRL_UNMASKED));
}

void qcom_adreno_raise(QcomAdrenoState *s, uint32_t bits)
{
    s->regs[GMU_RBBM_INT_UNMASKED_STATUS] |= bits;
    adreno_update_irqs(s);
}

static bool adreno_gx_is_on(QcomAdrenoState *s)
{
    uint32_t val = address_space_ldl_le(&address_space_memory,
                                        s->base + GX_GDSCR,
                                        MEMTXATTRS_UNSPECIFIED, NULL);

    return val & GDSCR_PWR_ON;
}

static uint64_t gmu_counter(void)
{
    return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), XO_HZ,
                    NANOSECONDS_PER_SECOND);
}

static int64_t xo_to_ns(uint32_t cycles)
{
    return muldiv64(cycles, NANOSECONDS_PER_SECOND, XO_HZ);
}

static void gmu_timer(void *opaque)
{
    QcomAdrenoTimer *t = opaque;

    t->expired = true;
    trace_qcom_adreno_timer(t - t->gpu->timer);
    adreno_update_irqs(t->gpu);
}

static void gmu_timer_write(QcomAdrenoState *s, unsigned n, uint32_t value)
{
    QcomAdrenoTimer *t = &s->timer[n];

    t->expired = false;
    if (value & TIMER_ENABLE) {
        timer_mod(t->timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                            xo_to_ns(value & TIMER_COUNT));
    } else {
        timer_del(t->timer);
    }
    adreno_update_irqs(s);
}

static void gmu_watchdog_restart(QcomAdrenoState *s)
{
    if (s->regs[GMU_WDOG_CTRL] & WDOG_CTRL_ENABLE) {
        timer_mod(s->watchdog, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                               xo_to_ns(s->regs[GMU_WDOG_BARK_TIME]));
    } else {
        timer_del(s->watchdog);
    }
}

static void gmu_watchdog(void *opaque)
{
    QcomAdrenoState *s = opaque;
    uint32_t bark = s->regs[GMU_WDOG_BARK_TIME];
    uint32_t bite = s->regs[GMU_WDOG_BITE_TIME];

    if (!s->watchdog_expired) {
        s->watchdog_expired = true;
        timer_mod(s->watchdog, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                               xo_to_ns(bite > bark ? bite - bark : 1));
    } else {
        s->regs[GMU_AO_HOST_INTERRUPT_STATUS] |= AO_HOST_WDOG_BITE;
    }
    trace_qcom_adreno_watchdog();
    adreno_update_irqs(s);
}

static void gmu_set_reset(QcomAdrenoState *s, bool reset)
{
    ARMCPU *cpu = s->armv7m.cpu;

    if (reset == !s->running) {
        return;
    }
    trace_qcom_adreno_gmu_reset(reset);
    s->running = !reset;
    if (reset) {
        arm_set_cpu_off(arm_cpu_mp_affinity(cpu));
        for (int i = 0; i < QCOM_ADRENO_NUM_TIMERS; i++) {
            timer_del(s->timer[i].timer);
            s->timer[i].expired = false;
        }
        timer_del(s->watchdog);
        s->watchdog_expired = false;
        s->regs[GMU_WDOG_CTRL] = 0;
        adreno_update_irqs(s);
    } else {
        device_cold_reset(DEVICE(&s->armv7m.nvic));
        arm_set_cpu_on_and_reset(arm_cpu_mp_affinity(cpu));
    }
}

static void acd_counter_write(QcomAdrenoState *s, uint32_t value)
{
    uint32_t dco = s->regs[ACD_DCO];
    uint32_t code = extract32(dco, 8, 8) | extract32(dco, 23, 2) << 8;
    uint64_t window = extract32(value, 8, 16) * (1000000000000ULL / XO_HZ);

    if (value & ACD_COUNTER_START) {
        s->acd_count = window / (ACD_DCO_MIN_PS + code * ACD_DCO_STEP_PS);
    }
}

static uint32_t acd_status(QcomAdrenoState *s)
{
    switch (s->regs[ACD_STATUS_SELECT] & 0x1f) {
    case ACD_STATUS_COUNT:
        return s->acd_count;
    case ACD_STATUS_DELAY:
        return ACD_DELAY_VALUE;
    default:
        /* Nothing is busy */
        return 0;
    }
}

uint32_t qcom_adreno_reg_read(QcomAdrenoState *s, uint32_t reg)
{
    switch (reg) {
    case RBBM_GBIF_HALT_ACK:
        return s->regs[RBBM_GBIF_HALT];
    case GBIF_HALT_ACK:
        return s->regs[GBIF_HALT];
    case GMU_BUS_FLUSH_STATUS:
        return s->regs[GMU_BUS_FLUSH] & 1;
    case GMU_ICACHE_STATUS:
        return s->regs[GMU_ICACHE_INVALIDATE] & 1;
    case GMU_DCACHE_STATUS:
        return s->regs[GMU_DCACHE_INVALIDATE] & 1;
    case RBBM_STATUS:
    case GMU_AO_GPU_CX_BUSY_STATUS:
        return qcom_adreno_cp_busy(s) ? GPU_BUSY_IGN_AHB : 0;
    case RBBM_PERFCTR_SRAM_INIT_STATUS:
        return s->regs[RBBM_PERFCTR_SRAM_INIT_CMD] & 1;
    case RBBM_PERFCTR_FLUSH_HOST_STATUS:
        return s->regs[RBBM_PERFCTR_FLUSH_HOST_CMD] & 1;
    case CP_ALWAYS_ON_COUNTER:
    case GMU_ALWAYS_ON_COUNTER_L:
        return gmu_counter();
    case CP_ALWAYS_ON_COUNTER + 1:
    case GMU_ALWAYS_ON_COUNTER_H:
        return gmu_counter() >> 32;
    case GMU_SPTPRAC_PWR_CLK_STATUS:
        return adreno_gx_is_on(s) ? 0 :
               PWR_STATUS_GX_OFF | PWR_STATUS_GX_CLK_OFF;
    case ACD_STATUS:
        return acd_status(s);
    case CPR_STATUS:
        return CPR_STATUS_DONE;
    default:
        return reg < ARRAY_SIZE(s->regs) ? s->regs[reg] : 0;
    }
}

static uint64_t adreno_read(void *opaque, hwaddr offset, unsigned size)
{
    uint32_t value = qcom_adreno_reg_read(opaque, offset / 4);

    trace_qcom_adreno_read(current_cpu ? current_cpu->cpu_index : -1,
                           offset / 4, value);
    return value;
}

void qcom_adreno_reg_write(QcomAdrenoState *s, uint32_t reg, uint32_t value)
{
    uint32_t *r = s->regs;

    if (reg >= ARRAY_SIZE(s->regs)) {
        return;
    }
    switch (reg) {
    case RBBM_INT_0_STATUS:
    case RBBM_INT_1_STATUS:
    case RBBM_INT_2_STATUS:
    case RBBM_STATUS:
    case RBBM_GBIF_HALT_ACK:
    case GBIF_HALT_ACK:
    case GMU_GMU2HOST_INTR_INFO:
    case GMU_HOST2GMU_INTR_RAW_INFO:
    case GMU_HOST2GMU_INTR_INFO_0 ... GMU_HOST2GMU_INTR_INFO_3:
    case GMU_AO_HOST_INTERRUPT_STATUS:
    case GMU_RSCC_CONTROL_ACK:
    case GMU_AHB_FENCE_STATUS:
    case GMU_RBBM_INT_UNMASKED_STATUS:
    case GMU_ALWAYS_ON_COUNTER_L:
    case GMU_ALWAYS_ON_COUNTER_H:
    case GMU_SPTPRAC_PWR_CLK_STATUS:
    case GMU_LIMITS_LEVEL:
        return;
    }
    r[reg] = value;

    switch (reg) {
    case RBBM_INT_CLEAR_CMD:
        r[GMU_RBBM_INT_UNMASKED_STATUS] &= ~value;
        break;
    case GMU_CM3_SYSRESET:
        gmu_set_reset(s, value & 1);
        return;
    case GMU_TIMER_0 ... GMU_TIMER_3:
        gmu_timer_write(s, reg - GMU_TIMER_0, value);
        return;
    case GMU_WDOG_RESET:
    case GMU_WDOG_CTRL:
        s->watchdog_expired = false;
        gmu_watchdog_restart(s);
        break;
    case GMU_WDOG_CLEAR:
        s->watchdog_expired = false;
        break;
    case GMU_CM3_FW_INIT_RESULT:
        trace_qcom_adreno_gmu_init_result(value);
        return;
    case GMU_GMU2HOST_INTR_SET:
        trace_qcom_adreno_gmu_interrupt(value);
        r[GMU_GMU2HOST_INTR_INFO] |= value;
        break;
    case GMU_GMU2HOST_INTR_CLR:
        r[GMU_GMU2HOST_INTR_INFO] &= ~value;
        break;
    case GMU_HOST2GMU_INTR_SET:
        r[GMU_HOST2GMU_INTR_RAW_INFO] |= value;
        break;
    case GMU_HOST2GMU_INTR_CLR:
        r[GMU_HOST2GMU_INTR_RAW_INFO] &= ~value;
        break;
    case GMU_AO_HOST_INTERRUPT_CLR:
        r[GMU_AO_HOST_INTERRUPT_STATUS] &= ~value;
        break;
    case GMU_RSCC_CONTROL_REQ:
        r[GMU_RSCC_CONTROL_ACK] = value;
        if (s->rsc && (value & (RSCC_REQ_SLEEP | RSCC_REQ_WAKE))) {
            qcom_rpmh_rsc_set_sleep(s->rsc, 0, value & RSCC_REQ_SLEEP);
        }
        return;
    case GMU_AO_AHB_FENCE_CTRL:
        r[GMU_AHB_FENCE_STATUS] |= FENCE_STATUS_DONE;
        return;
    case ACD_COUNTER:
        acd_counter_write(s, value);
        return;
    case GMU_AHB_FENCE_STATUS_CLR:
        r[GMU_AHB_FENCE_STATUS] &= ~value;
        return;
    case RBBM_INT_0_MASK:
    case RBBM_INT_1_MASK:
    case RBBM_INT_2_MASK:
    case GMU_GMU2HOST_INTR_MASK:
    case GMU_HOST2GMU_INTR_EN_0 ... GMU_HOST2GMU_INTR_EN_3:
    case GMU_AO_HOST_INTERRUPT_MASK:
    case GMU_LIMITS_REQUEST:
        break;
    default:
        qcom_adreno_cp_reg_written(s, reg, value);
        return;
    }
    adreno_update_irqs(s);
}

static void adreno_write(void *opaque, hwaddr offset, uint64_t value,
                         unsigned size)
{
    trace_qcom_adreno_write(current_cpu ? current_cpu->cpu_index : -1,
                            offset / 4, value);
    qcom_adreno_reg_write(opaque, offset / 4, value);
}

static uint64_t adreno_high_read(void *opaque, hwaddr offset, unsigned size)
{
    return adreno_read(opaque, offset + QCOM_ADRENO_CC_END, size);
}

static void adreno_high_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    adreno_write(opaque, offset + QCOM_ADRENO_CC_END, value, size);
}

static uint64_t adreno_acd_read(void *opaque, hwaddr offset, unsigned size)
{
    return adreno_read(opaque, offset + QCOM_ADRENO_ACD, size);
}

static void adreno_acd_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    adreno_write(opaque, offset + QCOM_ADRENO_ACD, value, size);
}

static const MemoryRegionOps adreno_ops = {
    .read = adreno_read,
    .write = adreno_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps adreno_high_ops = {
    .read = adreno_high_read,
    .write = adreno_high_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static const MemoryRegionOps adreno_acd_ops = {
    .read = adreno_acd_read,
    .write = adreno_acd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 8 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

static void adreno_clear(QcomAdrenoState *s)
{
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[GMU_CM3_SYSRESET] = 1;
    s->regs[GMU_GMU2HOST_INTR_MASK] = UINT32_MAX;
    s->regs[GMU_AO_HOST_INTERRUPT_MASK] = UINT32_MAX;
    s->acd_count = 0;
    s->running = false;
    s->watchdog_expired = false;
    for (int i = 0; i < QCOM_ADRENO_NUM_TIMERS; i++) {
        timer_del(s->timer[i].timer);
        s->timer[i].expired = false;
    }
    timer_del(s->watchdog);
    qcom_adreno_cp_reset(s);
}

/*
 * Software turns the power domain off and on to start the GMU again, whose
 * firmware does not expect old state such as doorbells in the registers.
 */
static void adreno_power_off(void *opaque, int n, int level)
{
    QcomAdrenoState *s = opaque;

    if (!level) {
        return;
    }
    trace_qcom_adreno_power_off();
    gmu_set_reset(s, true);
    adreno_clear(s);
    adreno_update_irqs(s);
    address_space_set(&address_space_memory, s->base + GMU_CM3_ITCM * 4, 0,
                      QCOM_ADRENO_TCM_SIZE, MEMTXATTRS_UNSPECIFIED);
    address_space_set(&address_space_memory, s->base + GMU_CM3_DTCM * 4, 0,
                      QCOM_ADRENO_TCM_SIZE, MEMTXATTRS_UNSPECIFIED);
}

static void adreno_reset_hold(Object *obj, ResetType type)
{
    adreno_clear(QCOM_ADRENO(obj));
}

static void adreno_reset_exit(Object *obj, ResetType type)
{
    QcomAdrenoState *s = QCOM_ADRENO(obj);

    /* Nothing else resets the core. It stays off until its release. */
    if (s->armv7m.cpu) {
        cpu_reset(CPU(s->armv7m.cpu));
    }
}

static void adreno_init(Object *obj)
{
    QcomAdrenoState *s = QCOM_ADRENO(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->iomem, obj, &adreno_ops, s, TYPE_QCOM_ADRENO,
                          QCOM_ADRENO_CC);
    memory_region_init_io(&s->iomem_high, obj, &adreno_high_ops, s,
                          TYPE_QCOM_ADRENO ".high",
                          QCOM_ADRENO_SIZE - QCOM_ADRENO_CC_END);
    memory_region_init_io(&s->iomem_acd, obj, &adreno_acd_ops, s,
                          TYPE_QCOM_ADRENO ".acd", QCOM_ADRENO_ACD_SIZE);
    sysbus_init_mmio(sbd, &s->iomem);
    sysbus_init_mmio(sbd, &s->iomem_high);
    sysbus_init_mmio(sbd, &s->iomem_acd);
    sysbus_init_irq(sbd, &s->irq);
    sysbus_init_irq(sbd, &s->hfi_irq);
    sysbus_init_irq(sbd, &s->gmu_irq);

    object_initialize_child(obj, "cluster", &s->cluster, TYPE_CPU_CLUSTER);
    object_initialize_child(OBJECT(&s->cluster), "gmu", &s->armv7m,
                            TYPE_ARMV7M);
    s->clk = qdev_init_clock_in(DEVICE(obj), "gmu-clk", NULL, NULL, 0);
    qdev_init_gpio_in_named(DEVICE(obj), adreno_power_off, "power-off", 1);
}

static void adreno_realize(DeviceState *dev, Error **errp)
{
    QcomAdrenoState *s = QCOM_ADRENO(dev);
    DeviceState *armv7m = DEVICE(&s->armv7m);
    Object *obj = OBJECT(dev);

    if (!s->memory || !s->gmu_dma || !s->gpu_dma) {
        error_setg(errp, "memory, gmu-dma, or gpu-dma property was not set");
        return;
    }
    address_space_init(&s->gpu_as, s->gpu_dma, "adreno");
    qcom_adreno_cp_init(s);

    for (int i = 0; i < QCOM_ADRENO_NUM_TIMERS; i++) {
        s->timer[i].gpu = s;
        s->timer[i].timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gmu_timer,
                                         &s->timer[i]);
    }
    s->watchdog = timer_new_ns(QEMU_CLOCK_VIRTUAL, gmu_watchdog, s);

    memory_region_init_ram(&s->itcm, obj, "gmu.itcm", QCOM_ADRENO_TCM_SIZE,
                           &error_fatal);
    memory_region_init_ram(&s->dtcm, obj, "gmu.dtcm", QCOM_ADRENO_TCM_SIZE,
                           &error_fatal);
    memory_region_init_alias(&s->itcm_alias, obj, "gmu.itcm-alias", &s->itcm,
                             0, QCOM_ADRENO_TCM_SIZE);
    memory_region_init_alias(&s->dtcm_alias, obj, "gmu.dtcm-alias", &s->dtcm,
                             0, QCOM_ADRENO_TCM_SIZE);
    memory_region_add_subregion_overlap(&s->iomem, GMU_CM3_ITCM * 4, &s->itcm,
                                        1);
    memory_region_add_subregion_overlap(&s->iomem, GMU_CM3_DTCM * 4, &s->dtcm,
                                        1);

    memory_region_init(&s->view, obj, "gmu.view", 4 * GiB);
    memory_region_init_alias(&s->dma_alias, obj, "gmu.dma", s->gmu_dma, 0,
                             4 * GiB);
    memory_region_add_subregion_overlap(&s->view, 0, &s->dma_alias, -1);
    memory_region_add_subregion(&s->view, GMU_ITCM, &s->itcm_alias);
    memory_region_add_subregion(&s->view, GMU_DTCM, &s->dtcm_alias);
    for (int i = 0; i < ARRAY_SIZE(gmu_windows); i++) {
        memory_region_init_alias(&s->window[i], obj, "gmu.window[*]",
                                 s->memory, s->base, 1 * MiB);
        memory_region_add_subregion(&s->view, gmu_windows[i], &s->window[i]);
    }

    qdev_connect_clock_in(armv7m, "cpuclk", s->clk);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m3"));
    qdev_prop_set_uint32(armv7m, "num-irq", QCOM_ADRENO_NUM_IRQS);
    qdev_prop_set_bit(armv7m, "start-powered-off", true);
    object_property_set_link(OBJECT(armv7m), "memory", OBJECT(&s->view),
                             &error_abort);
    if (!sysbus_realize(SYS_BUS_DEVICE(armv7m), errp)) {
        return;
    }
    qdev_pass_gpios(armv7m, dev, NULL);

    /* This looks for the CPU, which was created just now */
    qdev_prop_set_uint32(DEVICE(&s->cluster), "cluster-id", s->cluster_id);
    qdev_realize(DEVICE(&s->cluster), NULL, errp);
}

static const VMStateDescription vmstate_adreno_timer = {
    .name = TYPE_QCOM_ADRENO "-timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_TIMER_PTR(timer, QcomAdrenoTimer),
        VMSTATE_BOOL(expired, QcomAdrenoTimer),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_adreno_ib = {
    .name = TYPE_QCOM_ADRENO "-ib",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(addr, QcomAdrenoIb),
        VMSTATE_UINT32(dwords, QcomAdrenoIb),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_adreno_cp = {
    .name = TYPE_QCOM_ADRENO "-cp",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(ib, QcomAdrenoCp, QCOM_ADRENO_MAX_IBS, 1,
                             vmstate_adreno_ib, QcomAdrenoIb),
        VMSTATE_UINT32(level, QcomAdrenoCp),
        VMSTATE_UINT32(marker, QcomAdrenoCp),
        VMSTATE_UINT32(predicates, QcomAdrenoCp),
        VMSTATE_BOOL(running, QcomAdrenoCp),
        VMSTATE_BOOL(waiting, QcomAdrenoCp),
        VMSTATE_BOOL(protect, QcomAdrenoCp),
        VMSTATE_STRUCT(preamble, QcomAdrenoCp, 1, vmstate_adreno_ib,
                       QcomAdrenoIb),
        VMSTATE_STRUCT(postamble, QcomAdrenoCp, 1, vmstate_adreno_ib,
                       QcomAdrenoIb),
        VMSTATE_UINT64(record, QcomAdrenoCp),
        VMSTATE_BOOL(preempt, QcomAdrenoCp),
        VMSTATE_BOOL(yield, QcomAdrenoCp),
        VMSTATE_BOOL(leaving, QcomAdrenoCp),
        VMSTATE_BOOL(leaving_protect, QcomAdrenoCp),
        VMSTATE_TIMER_PTR(timer, QcomAdrenoCp),
        VMSTATE_END_OF_LIST()
    },
};

static int adreno_post_load(void *opaque, int version_id)
{
    QcomAdrenoState *s = opaque;

    if (s->cp.level > QCOM_ADRENO_MAX_IBS) {
        return -EINVAL;
    }
    qemu_bh_schedule(s->cp.bh);
    return 0;
}

/* Before there was a graphics pipeline, nothing had these */
static const VMStateDescription vmstate_adreno_gfx = {
    .name = TYPE_QCOM_ADRENO "/graphics",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(cp.group, QcomAdrenoState, QCOM_ADRENO_NUM_GROUPS,
                             1, vmstate_adreno_ib, QcomAdrenoIb),
        VMSTATE_UINT32_ARRAY(cp.group_flags, QcomAdrenoState,
                             QCOM_ADRENO_NUM_GROUPS),
        VMSTATE_UINT32(cp.groups_pending, QcomAdrenoState),
        VMSTATE_STRUCT_POINTER(gfx, QcomAdrenoState, vmstate_qcom_adreno_3d,
                               QcomAdreno3d),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_adreno = {
    .name = TYPE_QCOM_ADRENO,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = adreno_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(cp, QcomAdrenoState, 1, vmstate_adreno_cp,
                       QcomAdrenoCp),
        VMSTATE_UINT32_ARRAY(regs, QcomAdrenoState, QCOM_ADRENO_SIZE / 4),
        VMSTATE_CLOCK(clk, QcomAdrenoState),
        VMSTATE_STRUCT_ARRAY(timer, QcomAdrenoState, QCOM_ADRENO_NUM_TIMERS,
                             1, vmstate_adreno_timer, QcomAdrenoTimer),
        VMSTATE_TIMER_PTR(watchdog, QcomAdrenoState),
        VMSTATE_UINT32(acd_count, QcomAdrenoState),
        VMSTATE_BOOL(running, QcomAdrenoState),
        VMSTATE_BOOL(watchdog_expired, QcomAdrenoState),
        VMSTATE_END_OF_LIST()
    },
    .subsections = (const VMStateDescription * const []) {
        &vmstate_adreno_gfx,
        NULL
    },
};

static const Property adreno_properties[] = {
    DEFINE_PROP_LINK("memory", QcomAdrenoState, memory, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("gmu-dma", QcomAdrenoState, gmu_dma, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("gpu-dma", QcomAdrenoState, gpu_dma, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_LINK("rsc", QcomAdrenoState, rsc, TYPE_QCOM_RPMH_RSC,
                     QcomRpmhRscState *),
    DEFINE_PROP_UINT64("base", QcomAdrenoState, base, 0),
    DEFINE_PROP_UINT32("cluster-id", QcomAdrenoState, cluster_id, 2),
};

static void adreno_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    dc->desc = "Qualcomm Adreno GPU";
    dc->realize = adreno_realize;
    dc->vmsd = &vmstate_adreno;
    /* Needs the rest of the SoC */
    dc->user_creatable = false;
    rc->phases.hold = adreno_reset_hold;
    rc->phases.exit = adreno_reset_exit;
    device_class_set_props(dc, adreno_properties);
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);
}

static const TypeInfo adreno_types[] = {
    {
        .name = TYPE_QCOM_ADRENO,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomAdrenoState),
        .instance_init = adreno_init,
        .class_init = adreno_class_init,
    },
};
DEFINE_TYPES(adreno_types)
