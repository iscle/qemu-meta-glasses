/*
 * Qualcomm power management ICs on an SPMI bus
 *
 * The registers of a slave address are storage, with the identification and
 * the status bits software waits for on top. Register layouts follow the
 * Linux drivers for the peripherals.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/bitops.h"
#include "qemu/bswap.h"
#include "qemu/cutils.h"
#include "qemu/timer.h"
#include "hw/core/irq.h"
#include "hw/misc/qcom_spmi.h"
#include "migration/vmstate.h"
#include "system/rtc.h"

/* Common to all peripherals */
#define PERIPH_TYPE             0x04
#define PERIPH_SUBTYPE          0x05
#define PERIPH_INT_RT_STS       0x10
#define PERIPH_INT_SET_TYPE     0x11    /* 1: edge */
#define PERIPH_INT_POLARITY_HIGH 0x12
#define PERIPH_INT_POLARITY_LOW 0x13
#define PERIPH_INT_LATCHED_CLR  0x14
#define PERIPH_INT_EN_SET       0x15
#define PERIPH_INT_EN_CLR       0x16
#define PERIPH_INT_LATCHED_STS  0x18
#define PERIPH_INT_PENDING_STS  0x19

/* Regulators */
#define REG_STATUS1             0x08
#define   STATUS1_VREG_READY    BIT(7)
/* What software looks at in PM8150 before revision 3.0; not documented */
#define   STATUS1_VREG_OK       BIT(2)
#define REG_EN_CTL              0x46
#define   EN_CTL_ENABLE         BIT(7)

#define PERIPH_ID(base, type, subtype) \
    { (base) + PERIPH_TYPE, type }, { (base) + PERIPH_SUBTYPE, subtype }

uint8_t qcom_pmic_read(QcomPmicState *s, uint16_t addr)
{
    QcomPmicClass *pc = QCOM_PMIC_GET_CLASS(s);

    return pc->read ? pc->read(s, addr) : s->regs[addr];
}

/* Latch interrupts, as far as they are enabled and not latched already */
static void pmic_latch(QcomPmicState *s, uint16_t base, uint8_t mask)
{
    mask &= s->regs[base + PERIPH_INT_EN_SET] &
            ~s->regs[base + PERIPH_INT_LATCHED_STS];
    if (mask) {
        s->regs[base + PERIPH_INT_LATCHED_STS] |= mask;
        qcom_spmi_arb_interrupt(s->arb, s->bus, s->sid, base >> 8, mask);
    }
}

static void pmic_latch_levels(QcomPmicState *s, uint16_t base)
{
    uint8_t level = s->regs[base + PERIPH_INT_RT_STS];

    pmic_latch(s, base, ~s->regs[base + PERIPH_INT_SET_TYPE] &
               ((level & s->regs[base + PERIPH_INT_POLARITY_HIGH]) |
                (~level & s->regs[base + PERIPH_INT_POLARITY_LOW])));
}

void qcom_pmic_set_irq(QcomPmicState *s, uint16_t base, unsigned n, bool level)
{
    uint8_t *status = &s->regs[base + PERIPH_INT_RT_STS];
    uint8_t polarity = level ? PERIPH_INT_POLARITY_HIGH :
                       PERIPH_INT_POLARITY_LOW;

    if (extract8(*status, n, 1) == level) {
        return;
    }
    *status ^= BIT(n);
    pmic_latch(s, base, BIT(n) & s->regs[base + PERIPH_INT_SET_TYPE] &
               s->regs[base + polarity]);
    pmic_latch_levels(s, base);
}

void qcom_pmic_write(QcomPmicState *s, uint16_t addr, uint8_t value)
{
    QcomPmicClass *pc = QCOM_PMIC_GET_CLASS(s);
    uint16_t base = addr & 0xff00;

    switch (addr & 0xff) {
    case 0 ... PERIPH_INT_RT_STS:
    case PERIPH_INT_LATCHED_STS:
    case PERIPH_INT_PENDING_STS:
        /* Identification and status registers */
        return;
    case PERIPH_INT_SET_TYPE:
    case PERIPH_INT_POLARITY_HIGH:
    case PERIPH_INT_POLARITY_LOW:
        s->regs[addr] = value;
        pmic_latch_levels(s, base);
        return;
    case PERIPH_INT_LATCHED_CLR:
        s->regs[base + PERIPH_INT_LATCHED_STS] &= ~value;
        pmic_latch_levels(s, base);
        return;
    case PERIPH_INT_EN_SET:
    case PERIPH_INT_EN_CLR:
        /* Both read as the enabled interrupts */
        value = (addr & 0xff) == PERIPH_INT_EN_SET ? s->regs[addr] | value :
                s->regs[addr] & ~value;
        s->regs[base + PERIPH_INT_EN_SET] = value;
        s->regs[base + PERIPH_INT_EN_CLR] = value;
        pmic_latch_levels(s, base);
        return;
    }
    if (pc->write) {
        pc->write(s, addr, value);
    } else {
        s->regs[addr] = value;
    }
}

static void qcom_pmic_reset(DeviceState *dev)
{
    QcomPmicState *s = QCOM_PMIC(dev);
    QcomPmicClass *pc = QCOM_PMIC_GET_CLASS(s);

    memset(s->regs, 0, sizeof(s->regs));
    for (const QcomPmicReset *r = pc->reset; r && r->addr; r++) {
        s->regs[r->addr] = r->value;
    }
}

static const VMStateDescription vmstate_qcom_pmic = {
    .name = TYPE_QCOM_PMIC,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_UINT8_ARRAY(regs, QcomPmicState, 0x10000),
        VMSTATE_END_OF_LIST()
    },
};

static void qcom_pmic_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->vmsd = &vmstate_qcom_pmic;
    /* Attached to the SPMI arbiter by the board code */
    dc->user_creatable = false;
    device_class_set_legacy_reset(dc, qcom_pmic_reset);
}

/*
 * Programmable boot sequencer (PBS). Firmware loads a sequence into its RAM,
 * which follows the ROM in the address space of the memory interface, and
 * reads it back. The layout is that of the revisions below 5.1, as used by
 * Qualcomm's boot loader; the sequences are not executed.
 */
#define PBS_BASE                0x7000
#define PBS_REVISION2           (PBS_BASE + 0x01)
#define PBS_NUM_CLIENTS         (PBS_BASE + 0x07)
#define PBS_MEM_INTF_CFG        (PBS_BASE + 0x40)
#define   MEM_INTF_CFG_EN       BIT(7)
#define PBS_MEM_INTF_CTL        (PBS_BASE + 0x41)
#define   MEM_INTF_CTL_BURST    BIT(7)
#define   MEM_INTF_CTL_WR_EN    BIT(6)
#define PBS_MEM_INTF_ADDR_LSB   (PBS_BASE + 0x42)
#define PBS_MEM_INTF_ADDR_MSB   (PBS_BASE + 0x43)
#define PBS_MEM_INTF_WR_DATA0   (PBS_BASE + 0x48)
#define PBS_MEM_INTF_WR_DATA3   (PBS_BASE + 0x4b)
#define PBS_MEM_INTF_RD_DATA0   (PBS_BASE + 0x4c)
#define PBS_MEM_INTF_RD_DATA3   (PBS_BASE + 0x4f)
#define PBS_RAM_SIZE            (PBS_BASE + 0xa0)   /* units of 32 bytes */
#define PBS_ROM_SIZE            (PBS_BASE + 0xa2)   /* units of 32 bytes */
#define PBS_ROM_SIZE_SHIFT      (PBS_BASE + 0xa3)

static uint16_t pbs_addr(QcomPmicState *s)
{
    return lduw_le_p(&s->regs[PBS_MEM_INTF_ADDR_LSB]) & ~3;
}

static void pbs_advance(QcomPmicState *s)
{
    if (s->regs[PBS_MEM_INTF_CTL] & MEM_INTF_CTL_BURST) {
        stw_le_p(&s->regs[PBS_MEM_INTF_ADDR_LSB], pbs_addr(s) + 4);
    }
}

/*
 * ADC of the fifth generation, with 0x70e4 for 1.875 V. Measuring a
 * thermistor against a pull-up is no different. A result takes at least the
 * time for one sample; the settling time of the channel is not added.
 */
#define ADC_BASE                0x3100
#define ADC_IRQ_EOC             0
#define ADC_STATUS1             (ADC_BASE + 0x08)
#define   ADC_STATUS1_EOC       BIT(0)
#define   ADC_STATUS1_REQ_STS   BIT(1)
#define ADC_FAST_AVG_CTL        (ADC_BASE + 0x43)
#define   ADC_FAST_AVG_EN       BIT(7)
#define   ADC_FAST_AVG_SAMPLES(v) (1 << extract8(v, 0, 3))
#define ADC_CH_SEL_CTL          (ADC_BASE + 0x44)
#define ADC_EN_CTL1             (ADC_BASE + 0x46)
#define   ADC_EN                BIT(7)
#define ADC_CONV_REQ            (ADC_BASE + 0x47)
#define   ADC_CONV_REQ_REQ      BIT(7)
#define ADC_DATA0               (ADC_BASE + 0x50)
#define ADC_SAMPLE_NS           (263 * SCALE_US)
#define ADC_FULL_SCALE          0x70e4
#define ADC_FULL_SCALE_MV       1875

/* Channels which don't depend on the board */
#define ADC_CHANNEL_REF_1P25    0x01
#define ADC_CHANNEL_DIE_TEMP    0x06    /* 2 mV per Kelvin */
/* Thermistors or GPIOs with a pull-up of 100 kOhm */
#define ADC_CHANNEL_PU_FIRST    0x4c
#define ADC_CHANNEL_PU_LAST     0x55

void pm8150_set_adc_input(Pm8150MainState *s, uint8_t channel, uint16_t mv)
{
    s->adc_input[channel] = mv;
}

static uint16_t adc_code(QcomPmicState *s, uint8_t channel)
{
    return MIN(PM8150_MAIN(s)->adc_input[channel] * ADC_FULL_SCALE /
               ADC_FULL_SCALE_MV, INT16_MAX);
}

static void adc_start(QcomPmicState *s)
{
    Pm8150MainState *m = PM8150_MAIN(s);
    uint8_t avg = s->regs[ADC_FAST_AVG_CTL];
    unsigned samples = avg & ADC_FAST_AVG_EN ? ADC_FAST_AVG_SAMPLES(avg) : 1;

    if (!(s->regs[ADC_EN_CTL1] & ADC_EN)) {
        return;
    }
    s->regs[ADC_STATUS1] = ADC_STATUS1_REQ_STS;
    qcom_pmic_set_irq(s, ADC_BASE, ADC_IRQ_EOC, false);
    timer_mod(m->adc_timer, qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
              samples * ADC_SAMPLE_NS);
}

static void adc_done(void *opaque)
{
    QcomPmicState *s = opaque;

    stw_le_p(&s->regs[ADC_DATA0], adc_code(s, s->regs[ADC_CH_SEL_CTL]));
    s->regs[ADC_STATUS1] = ADC_STATUS1_EOC;
    qcom_pmic_set_irq(s, ADC_BASE, ADC_IRQ_EOC, true);
}

/*
 * Monitor which compares ADC channels with thresholds periodically. It has
 * eight channels, each of which measures one of those of the ADC.
 */
#define ADC_TM_BASE             0x3500
#define ADC_TM_IRQ_THRESHOLD    0
#define ADC_TM_CHANNELS         8
#define ADC_TM_STATUS_LOW       (ADC_TM_BASE + 0x0a)
#define ADC_TM_STATUS_HIGH      (ADC_TM_BASE + 0x0b)
#define ADC_TM_NUM_CHANNELS     (ADC_TM_BASE + 0x0f)
#define ADC_TM_INTERVAL1        (ADC_TM_BASE + 0x44)    /* 1 to 1000 ms */
#define ADC_TM_INTERVAL2        (ADC_TM_BASE + 0x45)    /* 100 ms and 1 s */
#define ADC_TM_EN_CTL1          (ADC_TM_BASE + 0x46)
#define ADC_TM_CONV_REQ         (ADC_TM_BASE + 0x47)
#define ADC_TM_CHANNEL(n)       (ADC_TM_BASE + 0x60 + (n) * 8)
/* Registers of a channel */
#define ADC_TM_CH_SEL           0
#define ADC_TM_LOW_THR          1
#define ADC_TM_HIGH_THR         3
#define ADC_TM_INTERVAL_SEL     5
#define ADC_TM_EN               7
#define   ADC_TM_EN_MEAS        BIT(7)
#define   ADC_TM_EN_HIGH        BIT(1)
#define   ADC_TM_EN_LOW         BIT(0)

/* The time between the measurements of a channel */
static int64_t adc_tm_interval(QcomPmicState *s, unsigned n)
{
    uint8_t timer;

    switch (s->regs[ADC_TM_CHANNEL(n) + ADC_TM_INTERVAL_SEL] & 3) {
    case 0:
        timer = extract8(s->regs[ADC_TM_INTERVAL1], 0, 4);
        return timer ? (1000 * SCALE_MS) >> (11 - MIN(timer, 11)) : 0;
    case 1:
        return extract8(s->regs[ADC_TM_INTERVAL2], 4, 4) * 100 * SCALE_MS;
    case 2:
        return extract8(s->regs[ADC_TM_INTERVAL2], 0, 4) * 1000 * SCALE_MS;
    default:
        return 0;
    }
}

/* All channels are measured at the shortest of their intervals */
static void adc_tm_schedule(QcomPmicState *s)
{
    int64_t interval = 0;

    if (s->regs[ADC_TM_EN_CTL1] & ADC_EN) {
        for (int i = 0; i < ADC_TM_CHANNELS; i++) {
            int64_t next = adc_tm_interval(s, i);

            if (next && (!interval || next < interval) &&
                (s->regs[ADC_TM_CHANNEL(i) + ADC_TM_EN] & ADC_TM_EN_MEAS)) {
                interval = next;
            }
        }
    }
    if (interval) {
        timer_mod(PM8150_MAIN(s)->adc_tm_timer,
                  qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + interval);
    } else {
        timer_del(PM8150_MAIN(s)->adc_tm_timer);
    }
}

static void adc_tm_measure(void *opaque)
{
    QcomPmicState *s = opaque;
    uint8_t low = 0, high = 0;

    for (int i = 0; i < ADC_TM_CHANNELS; i++) {
        uint8_t *ch = &s->regs[ADC_TM_CHANNEL(i)];
        int16_t code = adc_code(s, ch[ADC_TM_CH_SEL]);

        if (!(ch[ADC_TM_EN] & ADC_TM_EN_MEAS)) {
            continue;
        }
        if ((ch[ADC_TM_EN] & ADC_TM_EN_LOW) &&
            code < ldsw_le_p(&ch[ADC_TM_LOW_THR])) {
            low |= BIT(i);
        }
        if ((ch[ADC_TM_EN] & ADC_TM_EN_HIGH) &&
            code > ldsw_le_p(&ch[ADC_TM_HIGH_THR])) {
            high |= BIT(i);
        }
    }
    s->regs[ADC_TM_STATUS_LOW] = low;
    s->regs[ADC_TM_STATUS_HIGH] = high;
    qcom_pmic_set_irq(s, ADC_TM_BASE, ADC_TM_IRQ_THRESHOLD, false);
    qcom_pmic_set_irq(s, ADC_TM_BASE, ADC_TM_IRQ_THRESHOLD, low || high);
    adc_tm_schedule(s);
}

/*
 * Real-time clock: a counter of seconds and one alarm. It follows the virtual
 * clock, as the guest compares it to its other timers when it wakes up.
 */
#define RTC_WRITE               0x6040
#define RTC_CTRL                0x6046
#define   RTC_CTRL_ENABLE       BIT(7)
#define RTC_READ                0x6048
#define RTC_ALARM_BASE          0x6100
#define RTC_ALARM               (RTC_ALARM_BASE + 0x40)
#define RTC_ALARM_CTRL          (RTC_ALARM_BASE + 0x46)
#define   RTC_ALARM_ENABLE      BIT(7)
#define RTC_ALARM_CTRL2         (RTC_ALARM_BASE + 0x48)
#define   RTC_ALARM_CLEAR       BIT(0)
#define RTC_ALARM_IRQ           1

static int64_t rtc_now_ns(Pm8150MainState *s)
{
    return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) + s->rtc_offset;
}

static uint32_t rtc_seconds(Pm8150MainState *s)
{
    return rtc_now_ns(s) / NANOSECONDS_PER_SECOND;
}

static void rtc_schedule(Pm8150MainState *s)
{
    uint8_t *regs = s->parent_obj.regs;
    int64_t alarm = (int64_t)ldl_le_p(&regs[RTC_ALARM]) *
                    NANOSECONDS_PER_SECOND;

    if ((regs[RTC_ALARM_CTRL] & RTC_ALARM_ENABLE) && alarm > rtc_now_ns(s)) {
        timer_mod_ns(s->rtc_timer, alarm - s->rtc_offset);
    } else {
        timer_del(s->rtc_timer);
    }
}

static void rtc_alarm(void *opaque)
{
    qcom_pmic_set_irq(opaque, RTC_ALARM_BASE, RTC_ALARM_IRQ, true);
}

static void rtc_write(Pm8150MainState *s, unsigned n, uint8_t value)
{
    uint32_t now = rtc_seconds(s);
    uint32_t set = deposit32(now, n * 8, 8, value);

    s->rtc_offset += ((int64_t)set - now) * NANOSECONDS_PER_SECOND;
    rtc_schedule(s);
}

static uint8_t pm8150_main_read(QcomPmicState *s, uint16_t addr)
{
    uint8_t value;

    switch (addr) {
    case PBS_MEM_INTF_RD_DATA0 ... PBS_MEM_INTF_RD_DATA3:
        if (!(s->regs[PBS_MEM_INTF_CFG] & MEM_INTF_CFG_EN)) {
            return 0;
        }
        value = PM8150_MAIN(s)->pbs_mem[pbs_addr(s) +
                                        addr - PBS_MEM_INTF_RD_DATA0];
        if (addr == PBS_MEM_INTF_RD_DATA3) {
            pbs_advance(s);
        }
        return value;
    case RTC_READ ... RTC_READ + 3:
        return rtc_seconds(PM8150_MAIN(s)) >> ((addr - RTC_READ) * 8);
    default:
        return s->regs[addr];
    }
}

/* GPIOs. Only the outputs are connected. */
#define GPIO_BASE(n)            (0xc000 + (n) * 0x100)
#define GPIO_MODE_CTL           0x40
#define   GPIO_MODE(v)          extract8(v, 0, 2)
#define   GPIO_MODE_IN          0
#define   GPIO_MODE_ANALOG      3
#define GPIO_DIG_OUT_SOURCE_CTL 0x44
#define   GPIO_OUT_HIGH         BIT(7)
#define GPIO_EN_CTL             0x46
#define   GPIO_EN               BIT(7)

static void gpio_update(QcomPmicState *s, unsigned n)
{
    const uint8_t *regs = &s->regs[GPIO_BASE(n)];
    uint8_t mode = GPIO_MODE(regs[GPIO_MODE_CTL]);

    qemu_set_irq(PM8150_MAIN(s)->gpio[n],
                 (regs[GPIO_EN_CTL] & GPIO_EN) && mode != GPIO_MODE_IN &&
                 mode != GPIO_MODE_ANALOG &&
                 (regs[GPIO_DIG_OUT_SOURCE_CTL] & GPIO_OUT_HIGH));
}

static void pm8150_main_write(QcomPmicState *s, uint16_t addr, uint8_t value)
{
    switch (addr) {
    case PBS_RAM_SIZE ... PBS_ROM_SIZE_SHIFT:
        return;
    case RTC_WRITE ... RTC_WRITE + 3:
        rtc_write(PM8150_MAIN(s), addr - RTC_WRITE, value);
        return;
    case RTC_ALARM_CTRL2:
        if (value & RTC_ALARM_CLEAR) {
            qcom_pmic_set_irq(s, RTC_ALARM_BASE, RTC_ALARM_IRQ, false);
        }
        return;
    }
    s->regs[addr] = value;
    if (addr >= GPIO_BASE(0) && addr < GPIO_BASE(PM8150_NUM_GPIOS)) {
        gpio_update(s, (addr - GPIO_BASE(0)) >> 8);
    }
    if ((addr >= RTC_ALARM && addr < RTC_ALARM + 4) ||
        addr == RTC_ALARM_CTRL) {
        rtc_schedule(PM8150_MAIN(s));
    }
    if (addr == ADC_CONV_REQ && (value & ADC_CONV_REQ_REQ)) {
        adc_start(s);
    }
    if ((addr == ADC_TM_CONV_REQ && (value & ADC_CONV_REQ_REQ)) ||
        (addr == ADC_TM_EN_CTL1 && !(value & ADC_EN))) {
        adc_tm_schedule(s);
    }
    if (addr == PBS_MEM_INTF_WR_DATA3 &&
        (s->regs[PBS_MEM_INTF_CFG] & MEM_INTF_CFG_EN) &&
        (s->regs[PBS_MEM_INTF_CTL] & MEM_INTF_CTL_WR_EN)) {
        uint16_t mem = pbs_addr(s);

        /* The ROM comes first */
        if (mem >= (s->regs[PBS_ROM_SIZE] <<
                    (s->regs[PBS_ROM_SIZE_SHIFT] & 3)) * 32) {
            memcpy(&PM8150_MAIN(s)->pbs_mem[mem],
                   &s->regs[PBS_MEM_INTF_WR_DATA0], 4);
        }
        pbs_advance(s);
    }
}

/* Shared memory (SDAM): 8 blocks, with 128 bytes from offset 0x40 */
#define SDAM_BASE               0xb000
#define SDAM_COUNT              8
#define SDAM_MEM                0x40
#define SDAM_MEM_SIZE           128

/*
 * The battery keeps the PMIC on, and the SDAM with it, while the SoC restarts:
 * software leaves the reason for a restart there, for the boot loader.
 */
static void pm8150_main_reset(DeviceState *dev)
{
    QcomPmicState *s = QCOM_PMIC(dev);
    uint8_t sdam[SDAM_COUNT][SDAM_MEM_SIZE];

    timer_del(PM8150_MAIN(dev)->adc_timer);
    timer_del(PM8150_MAIN(dev)->adc_tm_timer);
    timer_del(PM8150_MAIN(dev)->rtc_timer);
    for (int i = 0; i < SDAM_COUNT; i++) {
        memcpy(sdam[i], &s->regs[SDAM_BASE + i * 0x100 + SDAM_MEM],
               SDAM_MEM_SIZE);
    }
    qcom_pmic_reset(dev);
    for (int i = 0; i < SDAM_COUNT; i++) {
        memcpy(&s->regs[SDAM_BASE + i * 0x100 + SDAM_MEM], sdam[i],
               SDAM_MEM_SIZE);
    }
}

/* Power-on peripheral */
#define PON_BASE                0x0800

static void pm8150_set_key(void *opaque, int n, int level)
{
    /* The numbers of the interrupts are those of the keys */
    qcom_pmic_set_irq(opaque, PON_BASE, n, level);
}

static void pm8150_main_init(Object *obj)
{
    Pm8150MainState *s = PM8150_MAIN(obj);
    struct tm now;

    s->adc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_done, s);
    s->adc_tm_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, adc_tm_measure, s);
    s->rtc_timer = timer_new_ns(QEMU_CLOCK_VIRTUAL, rtc_alarm, s);
    qemu_get_timedate(&now, 0);
    s->rtc_offset = mktimegm(&now) * NANOSECONDS_PER_SECOND -
                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    qdev_init_gpio_in_named(DEVICE(obj), pm8150_set_key, PM8150_KEYS,
                            PM8150_NUM_KEYS);
    qdev_init_gpio_out_named(DEVICE(obj), s->gpio, PM8150_GPIOS,
                             PM8150_NUM_GPIOS);
    /* Everything is at 25 degrees Celsius */
    s->adc_input[ADC_CHANNEL_REF_1P25] = 1250;
    s->adc_input[ADC_CHANNEL_DIE_TEMP] = 596;
    for (unsigned i = ADC_CHANNEL_PU_FIRST; i <= ADC_CHANNEL_PU_LAST; i++) {
        s->adc_input[i] = ADC_FULL_SCALE_MV / 2;
    }
}

static void pm8150_main_finalize(Object *obj)
{
    timer_free(PM8150_MAIN(obj)->adc_timer);
    timer_free(PM8150_MAIN(obj)->adc_tm_timer);
    timer_free(PM8150_MAIN(obj)->rtc_timer);
}

static const VMStateDescription vmstate_pm8150_main = {
    .name = TYPE_PM8150_MAIN,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT(parent_obj, Pm8150MainState, 1, vmstate_qcom_pmic,
                       QcomPmicState),
        VMSTATE_UINT8_ARRAY(pbs_mem, Pm8150MainState, PM8150_PBS_MEM_SIZE),
        VMSTATE_TIMER_PTR(adc_timer, Pm8150MainState),
        VMSTATE_TIMER_PTR(adc_tm_timer, Pm8150MainState),
        VMSTATE_UINT16_ARRAY(adc_input, Pm8150MainState,
                             PM8150_NUM_ADC_CHANNELS),
        VMSTATE_TIMER_PTR(rtc_timer, Pm8150MainState),
        VMSTATE_INT64(rtc_offset, Pm8150MainState),
        VMSTATE_END_OF_LIST()
    },
};

#define PON_REASON1             (PON_BASE + 0xc0)
#define   PON_REASON1_KPDPWR    BIT(7)
/*
 * Not documented. Boot firmware refuses to set up the regulators unless this
 * bit is set and never sets it, so it is taken to report that the power-on
 * sequence has completed.
 */
#define PON_STATUS              (PON_BASE + 0xda)
#define   PON_STATUS_COMPLETE   BIT(2)

/* PM8150 revision 2.0 */
#define PM8150_REVID(sid) \
    { 0x0102, 0x00 }, { 0x0103, 0x02 }, PERIPH_ID(0x0100, 0x51, 0x1e)

#define CLOCK(base, subtype)    PERIPH_ID(base, 0x06, subtype)
#define GPIO_LV(n)              PERIPH_ID(0xc000 + ((n) - 1) * 0x100, 0x10, 0x10)
#define GPIO_MV(n)              PERIPH_ID(0xc000 + ((n) - 1) * 0x100, 0x10, 0x11)
/* Shared memory, 128 bytes */
#define SDAM(base)              PERIPH_ID(base, 0x2e, 0x01), { (base) + 0x44, 4 }

static const QcomPmicReset pm8150_main_regs[] = {
    PM8150_REVID(0),
    PERIPH_ID(PON_BASE, 0x01, 0x04),    /* generation 2 */
    { PON_REASON1, PON_REASON1_KPDPWR },
    { PON_STATUS, PON_STATUS_COMPLETE },
    PERIPH_ID(0x2400, 0x09, 0x09),      /* die temperature alarm */
    { 0x2401, 0x01 },
    PERIPH_ID(0x2800, 0x02, 0x20),      /* coin cell charger */
    PERIPH_ID(0x3100, 0x08, 0x2f),      /* ADC */
    PERIPH_ID(ADC_TM_BASE, 0x08, 0x30), /* ADC threshold monitor */
    { ADC_TM_NUM_CHANNELS, ADC_TM_CHANNELS },
    /*
     * Runs power state sequences for the always-on processor. This is the
     * only other peripheral which the boot loader opens to the regulator
     * manager; its type is what the firmware of the processor looks for.
     */
    PERIPH_ID(0x3e00, 0x14, 0x36),
    /* Clock outputs, as on PM8998 */
    CLOCK(0x5000, 0x01),                /* crystal oscillator */
    CLOCK(0x5100, 0x08), CLOCK(0x5200, 0x08), CLOCK(0x5300, 0x08),
    CLOCK(0x5400, 0x09), CLOCK(0x5500, 0x09), CLOCK(0x5600, 0x09),
    CLOCK(0x5900, 0x0f), CLOCK(0x5a00, 0x0c),
    CLOCK(0x5b00, 0x0b), CLOCK(0x5c00, 0x0b),
    PERIPH_ID(0x6000, 0x07, 0x01),      /* RTC */
    { RTC_CTRL, RTC_CTRL_ENABLE },
    PERIPH_ID(0x6100, 0x07, 0x03),      /* RTC alarm */
    /* Revision and memory sizes assumed; firmware loads 4 KiB */
    PERIPH_ID(PBS_BASE, 0x16, 0x01),
    { PBS_REVISION2, 0x03 }, { PBS_NUM_CLIENTS, 6 },
    { PBS_RAM_SIZE, 0x80 }, { PBS_ROM_SIZE, 0x40 },
    SDAM(0xb000), SDAM(0xb100), SDAM(0xb200), SDAM(0xb300),
    SDAM(0xb400), SDAM(0xb500), SDAM(0xb600), SDAM(0xb700),
    GPIO_LV(1), GPIO_LV(2), GPIO_MV(3), GPIO_LV(4), GPIO_LV(5),
    GPIO_MV(6), GPIO_MV(7), GPIO_LV(8), GPIO_MV(9), GPIO_MV(10),
    { }
};

/*
 * Regulators of the "510" generation. The output voltage is in millivolts.
 * Firmware does not depend on the current rating in the LDO subtypes, which
 * is assumed.
 */
#define SMPS_BASE(n)            (0x1400 + ((n) - 1) * 0x300)
#define FTSMPS(n)               PERIPH_ID(SMPS_BASE(n), 0x1c, 0x0b)
#define HFSMPS(n)               PERIPH_ID(SMPS_BASE(n), 0x03, 0x0a), \
                                { SMPS_BASE(n) + 0x01, 0x04 }
#define LDO_BASE(n)             (0x4000 + ((n) - 1) * 0x100)
#define NLDO(n)                 PERIPH_ID(LDO_BASE(n), 0x04, 0x6b)
#define PLDO_LV(n)              PERIPH_ID(LDO_BASE(n), 0x04, 0x72)
#define PLDO_MV(n)              PERIPH_ID(LDO_BASE(n), 0x04, 0x7b)

static const QcomPmicReset pm8150_regulators_reset[] = {
    PM8150_REVID(1),
    FTSMPS(1), FTSMPS(2), FTSMPS(3), HFSMPS(4), HFSMPS(5),
    FTSMPS(6), FTSMPS(7), FTSMPS(8), FTSMPS(9), FTSMPS(10),
    NLDO(1), PLDO_MV(2), NLDO(3), NLDO(4), NLDO(5), NLDO(6),
    PLDO_MV(7), NLDO(8), NLDO(9), PLDO_MV(10), NLDO(11), PLDO_LV(12),
    PLDO_MV(13), PLDO_LV(14), PLDO_LV(15), PLDO_MV(16), PLDO_MV(17), NLDO(18),
    { }
};

static uint8_t pm8150_regulators_read(QcomPmicState *s, uint16_t addr)
{
    uint16_t base = addr & 0xff00;

    if ((addr & 0xff) == REG_STATUS1 && base >= 0x1400 &&
        (s->regs[base + REG_EN_CTL] & EN_CTL_ENABLE)) {
        return s->regs[addr] | STATUS1_VREG_READY | STATUS1_VREG_OK;
    }
    return s->regs[addr];
}

static void pm8150_main_class_init(ObjectClass *klass, const void *data)
{
    QcomPmicClass *pc = QCOM_PMIC_CLASS(klass);

    pc->reset = pm8150_main_regs;
    pc->read = pm8150_main_read;
    pc->write = pm8150_main_write;
    DEVICE_CLASS(klass)->desc = "PM8150 (control)";
    DEVICE_CLASS(klass)->vmsd = &vmstate_pm8150_main;
    device_class_set_legacy_reset(DEVICE_CLASS(klass), pm8150_main_reset);
}

static void pm8150_regulators_class_init(ObjectClass *klass, const void *data)
{
    QcomPmicClass *pc = QCOM_PMIC_CLASS(klass);

    pc->reset = pm8150_regulators_reset;
    pc->read = pm8150_regulators_read;
    DEVICE_CLASS(klass)->desc = "PM8150 (regulators)";
}

static const TypeInfo qcom_pmic_types[] = {
    {
        .name = TYPE_QCOM_PMIC,
        .parent = TYPE_DEVICE,
        .instance_size = sizeof(QcomPmicState),
        .class_size = sizeof(QcomPmicClass),
        .class_init = qcom_pmic_class_init,
        .abstract = true,
    },
    {
        .name = TYPE_PM8150_MAIN,
        .parent = TYPE_QCOM_PMIC,
        .instance_size = sizeof(Pm8150MainState),
        .instance_init = pm8150_main_init,
        .instance_finalize = pm8150_main_finalize,
        .class_init = pm8150_main_class_init,
    },
    {
        .name = TYPE_PM8150_REGULATORS,
        .parent = TYPE_QCOM_PMIC,
        .class_init = pm8150_regulators_class_init,
    },
};
DEFINE_TYPES(qcom_pmic_types)
