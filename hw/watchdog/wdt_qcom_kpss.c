/*
 * Qualcomm KPSS watchdog
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "hw/watchdog/wdt_qcom_kpss.h"
#include "system/watchdog.h"

#define WDT_RST         0x04
#define WDT_EN          0x08
#define WDT_STS         0x0c
#define WDT_BARK_TIME   0x10
#define WDT_BITE_TIME   0x14

#define WDT_CLK_HZ      32768
#define WDT_TIME_MASK   0xfffff

struct QcomKpssWdtState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    qemu_irq bark;
    QEMUTimer *bark_timer;
    QEMUTimer *bite_timer;

    uint32_t regs[0x1000 / 4];
    int64_t pet_ns;
    bool expired;
};

static int64_t wdt_ticks_to_ns(uint32_t ticks)
{
    return muldiv64(ticks & WDT_TIME_MASK, NANOSECONDS_PER_SECOND, WDT_CLK_HZ);
}

static void wdt_update(QcomKpssWdtState *s)
{
    if (s->regs[WDT_EN / 4] & 1) {
        timer_mod(s->bark_timer,
                  s->pet_ns + wdt_ticks_to_ns(s->regs[WDT_BARK_TIME / 4]));
        timer_mod(s->bite_timer,
                  s->pet_ns + wdt_ticks_to_ns(s->regs[WDT_BITE_TIME / 4]));
    } else {
        timer_del(s->bark_timer);
        timer_del(s->bite_timer);
    }
}

static void wdt_bark(void *opaque)
{
    QcomKpssWdtState *s = opaque;

    /* A zero bark time means that only the bite is in use */
    if (s->regs[WDT_BARK_TIME / 4] & WDT_TIME_MASK) {
        qemu_irq_raise(s->bark);
    }
}

static void wdt_bite(void *opaque)
{
    QcomKpssWdtState *s = opaque;

    s->expired = true;
    watchdog_perform_action();
}

static uint64_t wdt_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomKpssWdtState *s = opaque;

    if (offset == WDT_STS) {
        uint64_t ticks = 0;

        if (s->regs[WDT_EN / 4] & 1) {
            ticks = muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) - s->pet_ns,
                             WDT_CLK_HZ, NANOSECONDS_PER_SECOND);
        }
        /* bit 0: expired, then the counter and, above it, its live copy */
        return s->expired | (ticks & WDT_TIME_MASK) << 1;
    }
    return s->regs[offset / 4];
}

static void wdt_write(void *opaque, hwaddr offset, uint64_t value,
                      unsigned size)
{
    QcomKpssWdtState *s = opaque;

    switch (offset) {
    case WDT_RST:
        if (value & 1) {
            s->pet_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
            qemu_irq_lower(s->bark);
            wdt_update(s);
        }
        break;
    case WDT_STS:
        break;
    case WDT_EN:
        if ((value & 1) && !(s->regs[WDT_EN / 4] & 1)) {
            s->pet_ns = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
        }
        /* fall through */
    default:
        s->regs[offset / 4] = value;
        wdt_update(s);
        break;
    }
}

static const MemoryRegionOps wdt_ops = {
    .read = wdt_read,
    .write = wdt_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .impl = { .min_access_size = 4, .max_access_size = 4 },
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void wdt_reset(DeviceState *dev)
{
    QcomKpssWdtState *s = QCOM_KPSS_WDT(dev);

    memset(s->regs, 0, sizeof(s->regs));
    s->regs[WDT_BARK_TIME / 4] = WDT_TIME_MASK;
    s->regs[WDT_BITE_TIME / 4] = WDT_TIME_MASK;
    s->expired = false;
    wdt_update(s);
}

static void wdt_init(Object *obj)
{
    QcomKpssWdtState *s = QCOM_KPSS_WDT(obj);

    memory_region_init_io(&s->iomem, obj, &wdt_ops, s, TYPE_QCOM_KPSS_WDT,
                          0x1000);
    sysbus_init_mmio(SYS_BUS_DEVICE(obj), &s->iomem);
    sysbus_init_irq(SYS_BUS_DEVICE(obj), &s->bark);
    s->bark_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, wdt_bark, s);
    s->bite_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, wdt_bite, s);
}

static void wdt_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm KPSS watchdog";
    device_class_set_legacy_reset(dc, wdt_reset);
    set_bit(DEVICE_CATEGORY_WATCHDOG, dc->categories);
}

static const TypeInfo wdt_types[] = {
    {
        .name = TYPE_QCOM_KPSS_WDT,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomKpssWdtState),
        .instance_init = wdt_init,
        .class_init = wdt_class_init,
    },
};
DEFINE_TYPES(wdt_types)
