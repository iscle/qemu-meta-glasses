/*
 * Arm memory-mapped Generic Timer
 *
 * See the Arm Architecture Reference Manual, chapter "System Level
 * Implementation of the Generic Timer". The counter is the one which the
 * CPUs see in CNTPCT_EL0. The access controls in CNTNSAR, CNTACR and
 * CNTEL0ACR are stored but not enforced.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "qemu/host-utils.h"
#include "qemu/log.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/timer/arm_mmio_gtimer.h"
#include "migration/vmstate.h"

/* CNTCTLBase */
#define CTL_CNTFRQ      0x00
#define CTL_CNTNSAR     0x04
#define CTL_CNTTIDR     0x08
#define CTL_CNTACR      0x40
#define CTL_CNTVOFF     0x80

/* CNTBaseN and CNTEL0BaseN */
#define CNTPCT_LO       0x00
#define CNTPCT_HI       0x04
#define CNTVCT_LO       0x08
#define CNTVCT_HI       0x0c
#define CNTFRQ          0x10
#define CNTEL0ACR       0x14
#define CNTVOFF_LO      0x18
#define CNTVOFF_HI      0x1c
#define CNTP_CVAL_LO    0x20
#define CNTP_CVAL_HI    0x24
#define CNTP_TVAL       0x28
#define CNTP_CTL        0x2c
#define CNTV_CVAL_LO    0x30
#define CNTV_CVAL_HI    0x34
#define CNTV_TVAL       0x38
#define CNTV_CTL        0x3c
#define   CTL_ENABLE    BIT(0)
#define   CTL_IMASK     BIT(1)
#define   CTL_ISTATUS   BIT(2)

static uint64_t gtimer_count(ArmMmioGtimerState *s, unsigned frame, bool virt)
{
    /* As gt_get_countervalue() of the CPUs, which divides by the period */
    uint64_t period = NANOSECONDS_PER_SECOND / s->freq;
    uint64_t count = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / MAX(period, 1);

    return virt ? count - s->cntvoff[frame] : count;
}

static void gtimer_update(ArmMmioGtimerTimer *t)
{
    ArmMmioGtimerState *s = t->s;
    uint64_t period = MAX(NANOSECONDS_PER_SECOND / s->freq, 1);
    uint64_t now = gtimer_count(s, t->frame, t->virt);
    bool fired = (t->ctl & CTL_ENABLE) && now >= t->cval;

    qemu_set_irq(t->irq, fired && !(t->ctl & CTL_IMASK));
    if ((t->ctl & CTL_ENABLE) && !fired) {
        uint64_t ticks = t->cval - now;
        uint64_t ns;

        if (umul64_overflow(ticks, period, &ns) || ns > INT64_MAX / 2) {
            ns = INT64_MAX / 2;
        }
        timer_mod(t->qtimer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + ns);
    } else {
        timer_del(t->qtimer);
    }
}

static void gtimer_expired(void *opaque)
{
    gtimer_update(opaque);
}

static uint32_t gtimer_timer_read(ArmMmioGtimerTimer *t, hwaddr reg)
{
    uint64_t now = gtimer_count(t->s, t->frame, t->virt);

    switch (reg) {
    case CNTP_CVAL_LO:
        return t->cval;
    case CNTP_CVAL_HI:
        return t->cval >> 32;
    case CNTP_TVAL:
        return t->cval - now;
    default: /* CNTP_CTL */
        return t->ctl | ((t->ctl & CTL_ENABLE) && now >= t->cval ? CTL_ISTATUS
                                                                  : 0);
    }
}

static void gtimer_timer_write(ArmMmioGtimerTimer *t, hwaddr reg,
                               uint32_t value)
{
    switch (reg) {
    case CNTP_CVAL_LO:
        t->cval = deposit64(t->cval, 0, 32, value);
        break;
    case CNTP_CVAL_HI:
        t->cval = deposit64(t->cval, 32, 32, value);
        break;
    case CNTP_TVAL:
        t->cval = gtimer_count(t->s, t->frame, t->virt) + (int32_t)value;
        break;
    default: /* CNTP_CTL */
        t->ctl = value & (CTL_ENABLE | CTL_IMASK);
        break;
    }
    gtimer_update(t);
}

static uint64_t gtimer_frame_read(ArmMmioGtimerState *s, unsigned n,
                                  hwaddr offset, bool el0)
{
    switch (offset) {
    case CNTPCT_LO:
        return extract64(gtimer_count(s, n, false), 0, 32);
    case CNTPCT_HI:
        return gtimer_count(s, n, false) >> 32;
    case CNTVCT_LO:
        return extract64(gtimer_count(s, n, true), 0, 32);
    case CNTVCT_HI:
        return gtimer_count(s, n, true) >> 32;
    case CNTFRQ:
        return s->cntfrq;
    case CNTEL0ACR:
        return el0 ? 0 : s->cntel0acr[n];
    case CNTVOFF_LO:
        return el0 ? 0 : extract64(s->cntvoff[n], 0, 32);
    case CNTVOFF_HI:
        return el0 ? 0 : s->cntvoff[n] >> 32;
    case CNTP_CVAL_LO ... CNTP_CTL:
        return gtimer_timer_read(&s->timer[n][0], offset);
    case CNTV_CVAL_LO ... CNTV_CTL:
        return gtimer_timer_read(&s->timer[n][1],
                                 offset - CNTV_CVAL_LO + CNTP_CVAL_LO);
    default:
        return 0;
    }
}

static void gtimer_frame_write(ArmMmioGtimerState *s, unsigned n,
                               hwaddr offset, uint32_t value, bool el0)
{
    switch (offset) {
    case CNTEL0ACR:
        if (!el0) {
            s->cntel0acr[n] = value;
        }
        break;
    case CNTP_CVAL_LO ... CNTP_CTL:
        gtimer_timer_write(&s->timer[n][0], offset, value);
        break;
    case CNTV_CVAL_LO ... CNTV_CTL:
        gtimer_timer_write(&s->timer[n][1],
                           offset - CNTV_CVAL_LO + CNTP_CVAL_LO, value);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: write to read-only offset 0x%" HWADDR_PRIx "\n",
                      TYPE_ARM_MMIO_GTIMER, offset);
        break;
    }
}

/* The opaque of the frame regions is &s->frame[n] */
static unsigned gtimer_frame_index(void *opaque, ArmMmioGtimerState **s)
{
    *s = *(ArmMmioGtimerState **)opaque;
    return ((char *)opaque - (char *)(*s)->frame) / sizeof((*s)->frame[0]);
}

static uint64_t gtimer_base_read(void *opaque, hwaddr offset, unsigned size)
{
    ArmMmioGtimerState *s;
    unsigned n = gtimer_frame_index(opaque, &s);

    return gtimer_frame_read(s, n, offset, false);
}

static void gtimer_base_write(void *opaque, hwaddr offset, uint64_t value,
                              unsigned size)
{
    ArmMmioGtimerState *s;
    unsigned n = gtimer_frame_index(opaque, &s);

    gtimer_frame_write(s, n, offset, value, false);
}

static uint64_t gtimer_el0_read(void *opaque, hwaddr offset, unsigned size)
{
    ArmMmioGtimerState *s;
    unsigned n = gtimer_frame_index(opaque, &s);

    return gtimer_frame_read(s, n, offset, true);
}

static void gtimer_el0_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    ArmMmioGtimerState *s;
    unsigned n = gtimer_frame_index(opaque, &s);

    gtimer_frame_write(s, n, offset, value, true);
}

static uint64_t gtimer_ctl_read(void *opaque, hwaddr offset, unsigned size)
{
    ArmMmioGtimerState *s = opaque;
    uint32_t val = 0;

    switch (offset) {
    case CTL_CNTFRQ:
        return s->cntfrq;
    case CTL_CNTNSAR:
        return s->cntnsar;
    case CTL_CNTTIDR:
        /* Each frame is implemented, has a virtual timer and an EL0 view */
        for (unsigned n = 0; n < s->num_frames; n++) {
            val |= 7u << (4 * n);
        }
        return val;
    case CTL_CNTACR ... CTL_CNTACR + 0x1f:
        return s->cntacr[(offset - CTL_CNTACR) / 4];
    case CTL_CNTVOFF ... CTL_CNTVOFF + 0x3f:
        return extract64(s->cntvoff[(offset - CTL_CNTVOFF) / 8],
                         (offset & 4) * 8, 32);
    default:
        return 0;
    }
}

static void gtimer_ctl_write(void *opaque, hwaddr offset, uint64_t value,
                             unsigned size)
{
    ArmMmioGtimerState *s = opaque;
    unsigned n;

    switch (offset) {
    case CTL_CNTFRQ:
        s->cntfrq = value;
        break;
    case CTL_CNTNSAR:
        s->cntnsar = value & 0xff;
        break;
    case CTL_CNTACR ... CTL_CNTACR + 0x1f:
        s->cntacr[(offset - CTL_CNTACR) / 4] = value & 0x3f;
        break;
    case CTL_CNTVOFF ... CTL_CNTVOFF + 0x3f:
        n = (offset - CTL_CNTVOFF) / 8;
        s->cntvoff[n] = deposit64(s->cntvoff[n], (offset & 4) * 8, 32, value);
        gtimer_update(&s->timer[n][1]);
        break;
    default:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "%s: bad control write at offset 0x%" HWADDR_PRIx "\n",
                      TYPE_ARM_MMIO_GTIMER, offset);
        break;
    }
}

#define GTIMER_OPS(name)                                                \
    static const MemoryRegionOps gtimer_##name##_ops = {                \
        .read = gtimer_##name##_read,                                   \
        .write = gtimer_##name##_write,                                 \
        .endianness = DEVICE_LITTLE_ENDIAN,                             \
        .impl = { .min_access_size = 4, .max_access_size = 4 },         \
        .valid = { .min_access_size = 4, .max_access_size = 8 },        \
    }

GTIMER_OPS(ctl);
GTIMER_OPS(base);
GTIMER_OPS(el0);

static void gtimer_reset(DeviceState *dev)
{
    ArmMmioGtimerState *s = ARM_MMIO_GTIMER(dev);

    s->cntfrq = s->freq;
    s->cntnsar = 0;
    memset(s->cntacr, 0, sizeof(s->cntacr));
    memset(s->cntel0acr, 0, sizeof(s->cntel0acr));
    memset(s->cntvoff, 0, sizeof(s->cntvoff));
    for (unsigned n = 0; n < s->num_frames; n++) {
        for (unsigned v = 0; v < 2; v++) {
            s->timer[n][v].cval = 0;
            s->timer[n][v].ctl = 0;
            gtimer_update(&s->timer[n][v]);
        }
    }
}

static void gtimer_realize(DeviceState *dev, Error **errp)
{
    ArmMmioGtimerState *s = ARM_MMIO_GTIMER(dev);
    SysBusDevice *sbd = SYS_BUS_DEVICE(dev);

    if (!s->freq || s->freq > NANOSECONDS_PER_SECOND) {
        error_setg(errp, "invalid clock frequency");
        return;
    }
    if (!s->num_frames || s->num_frames > ARM_GTIMER_MAX_FRAMES) {
        error_setg(errp, "invalid number of frames");
        return;
    }
    memory_region_init_io(&s->ctl, OBJECT(s), &gtimer_ctl_ops, s,
                          "gtimer.ctl", ARM_GTIMER_PAGE);
    sysbus_init_mmio(sbd, &s->ctl);
    for (unsigned n = 0; n < s->num_frames; n++) {
        s->frame[n].s = s;
        memory_region_init_io(&s->frame[n].base, OBJECT(s), &gtimer_base_ops,
                              &s->frame[n], "gtimer.base", ARM_GTIMER_PAGE);
        memory_region_init_io(&s->frame[n].el0, OBJECT(s), &gtimer_el0_ops,
                              &s->frame[n], "gtimer.el0", ARM_GTIMER_PAGE);
        sysbus_init_mmio(sbd, &s->frame[n].base);
        sysbus_init_mmio(sbd, &s->frame[n].el0);
        for (unsigned v = 0; v < 2; v++) {
            ArmMmioGtimerTimer *t = &s->timer[n][v];

            t->s = s;
            t->frame = n;
            t->virt = v;
            t->qtimer = timer_new_ns(QEMU_CLOCK_VIRTUAL, gtimer_expired, t);
            sysbus_init_irq(sbd, &t->irq);
        }
    }
}

static int gtimer_post_load(void *opaque, int version_id)
{
    ArmMmioGtimerState *s = opaque;

    for (unsigned n = 0; n < s->num_frames; n++) {
        gtimer_update(&s->timer[n][0]);
        gtimer_update(&s->timer[n][1]);
    }
    return 0;
}

static const VMStateDescription vmstate_gtimer_timer = {
    .name = "arm-mmio-gtimer/timer",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT64(cval, ArmMmioGtimerTimer),
        VMSTATE_UINT32(ctl, ArmMmioGtimerTimer),
        VMSTATE_END_OF_LIST()
    },
};

static const VMStateDescription vmstate_gtimer = {
    .name = TYPE_ARM_MMIO_GTIMER,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = gtimer_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT32(cntfrq, ArmMmioGtimerState),
        VMSTATE_UINT32(cntnsar, ArmMmioGtimerState),
        VMSTATE_UINT32_ARRAY(cntacr, ArmMmioGtimerState,
                             ARM_GTIMER_MAX_FRAMES),
        VMSTATE_UINT32_ARRAY(cntel0acr, ArmMmioGtimerState,
                             ARM_GTIMER_MAX_FRAMES),
        VMSTATE_UINT64_ARRAY(cntvoff, ArmMmioGtimerState,
                             ARM_GTIMER_MAX_FRAMES),
        VMSTATE_STRUCT_2DARRAY(timer, ArmMmioGtimerState,
                               ARM_GTIMER_MAX_FRAMES, 2, 1,
                               vmstate_gtimer_timer, ArmMmioGtimerTimer),
        VMSTATE_END_OF_LIST()
    },
};

static const Property gtimer_properties[] = {
    DEFINE_PROP_UINT32("clock-frequency", ArmMmioGtimerState, freq, 0),
    DEFINE_PROP_UINT32("num-frames", ArmMmioGtimerState, num_frames, 1),
};

static void gtimer_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Arm memory-mapped Generic Timer";
    dc->realize = gtimer_realize;
    dc->vmsd = &vmstate_gtimer;
    device_class_set_legacy_reset(dc, gtimer_reset);
    device_class_set_props(dc, gtimer_properties);
}

static const TypeInfo gtimer_types[] = {
    {
        .name = TYPE_ARM_MMIO_GTIMER,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(ArmMmioGtimerState),
        .class_init = gtimer_class_init,
    },
};
DEFINE_TYPES(gtimer_types)
