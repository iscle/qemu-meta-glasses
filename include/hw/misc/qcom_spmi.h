/*
 * Qualcomm SPMI PMIC arbiter and the power management ICs behind it
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_MISC_QCOM_SPMI_H
#define HW_MISC_QCOM_SPMI_H

#include "hw/core/sysbus.h"
#include "qom/object.h"

#define SPMI_NUM_SIDS           16

/* One slave address of a PMIC: 256 peripherals with 256 registers each */
#define TYPE_QCOM_PMIC "qcom-pmic"
OBJECT_DECLARE_TYPE(QcomPmicState, QcomPmicClass, QCOM_PMIC)

typedef struct QcomSpmiArbState QcomSpmiArbState;

struct QcomPmicState {
    DeviceState parent_obj;

    uint8_t regs[0x10000];

    /* Where interrupts go */
    QcomSpmiArbState *arb;
    uint8_t bus;
    uint8_t sid;
};

struct QcomPmicClass {
    DeviceClass parent_class;

    /* Non-zero reset values, up to an entry with address 0 */
    const struct QcomPmicReset *reset;
    /* Optional hooks; the default is to load from and store to regs[] */
    uint8_t (*read)(QcomPmicState *s, uint16_t addr);
    void (*write)(QcomPmicState *s, uint16_t addr, uint8_t value);
};

typedef struct QcomPmicReset {
    uint16_t addr;
    uint8_t value;
} QcomPmicReset;

uint8_t qcom_pmic_read(QcomPmicState *s, uint16_t addr);
void qcom_pmic_write(QcomPmicState *s, uint16_t addr, uint8_t value);
/* Set the level of interrupt @n of the peripheral at @base */
void qcom_pmic_set_irq(QcomPmicState *s, uint16_t base, unsigned n, bool level);

/* PM8150: slave address 0 (control, ADC, GPIO) and 1 (regulators) */
#define TYPE_PM8150_MAIN "pm8150-main"
#define TYPE_PM8150_REGULATORS "pm8150-regulators"
OBJECT_DECLARE_SIMPLE_TYPE(Pm8150MainState, PM8150_MAIN)

#define PM8150_PBS_MEM_SIZE     0x10000
#define PM8150_NUM_ADC_CHANNELS 256

#define PM8150_NUM_GPIOS        10

struct Pm8150MainState {
    QcomPmicState parent_obj;

    /* Memory of the programmable boot sequencer */
    uint8_t pbs_mem[PM8150_PBS_MEM_SIZE];

    QEMUTimer *adc_timer;
    QEMUTimer *adc_tm_timer;
    /* What the ADC measures on each channel, after scaling, in millivolts */
    uint16_t adc_input[PM8150_NUM_ADC_CHANNELS];

    /* Alarm of the real-time clock, and the time at which that started */
    QEMUTimer *rtc_timer;
    int64_t rtc_offset;

    qemu_irq gpio[PM8150_NUM_GPIOS];
};

/* GPIO outputs of the main part, which start from pin 1 */
#define PM8150_GPIOS            "gpios"

/* GPIO inputs of the main part, high while the key on the pin is pressed */
#define PM8150_KEYS             "keys"
enum {
    PM8150_KEY_KPDPWR,
    PM8150_KEY_RESIN,
    PM8150_NUM_KEYS,
};

/* Channels of the ADC which depend on the board */
#define PM8150_ADC_VPH_PWR      0x83    /* system power, divided by 3 */
#define PM8150_ADC_VBAT_SNS     0x84    /* battery, divided by 3 */

void pm8150_set_adc_input(Pm8150MainState *s, uint8_t channel, uint16_t mv);

#define TYPE_QCOM_SPMI_ARB "qcom-spmi-arb"
OBJECT_DECLARE_SIMPLE_TYPE(QcomSpmiArbState, QCOM_SPMI_ARB)

/*
 * QEMU interface:
 *  + QOM properties "num-apids-bus0" and "num-apids-bus1": number of channels
 *  + sysbus MMIO region 0: core, configuration, observers, interrupt status
 *  + sysbus MMIO region 1: read/write channels
 *  + sysbus IRQs 0-7: interrupts of the PMICs, one for each EE
 */

#define SPMI_ARB_NUM_BUSES      2
#define SPMI_ARB_NUM_APIDS      1024
#define SPMI_ARB_NUM_EES        8
#define SPMI_ARB_SIZE           0x200000

typedef struct QcomSpmiChannel {
    uint32_t status;
    uint32_t wdata[2];
    uint32_t rdata[2];
    uint32_t cmd;
} QcomSpmiChannel;

typedef struct QcomSpmiPeriphIrq {
    uint32_t enable;
    uint32_t status;
} QcomSpmiPeriphIrq;

struct QcomSpmiArbState {
    SysBusDevice parent_obj;

    MemoryRegion iomem;
    MemoryRegion channels;
    uint32_t apids[SPMI_ARB_NUM_BUSES];

    /* Configuration block, storage only */
    uint32_t cfg[0x100000 / 4];
    /* Read/write channels, then one set of read-only channels per EE */
    QcomSpmiChannel ch[1 + SPMI_ARB_NUM_EES][SPMI_ARB_NUM_APIDS];

    QcomSpmiPeriphIrq periph_irq[SPMI_ARB_NUM_APIDS];
    qemu_irq irq[SPMI_ARB_NUM_EES];

    QcomPmicState *pmic[SPMI_ARB_NUM_BUSES][SPMI_NUM_SIDS];
};

/* Connect @pmic to slave address @sid of @bus; before realize */
void qcom_spmi_arb_attach(QcomSpmiArbState *s, unsigned bus, unsigned sid,
                          QcomPmicState *pmic);
/* A PMIC reports that the interrupts @mask of a peripheral were latched */
void qcom_spmi_arb_interrupt(QcomSpmiArbState *s, unsigned bus, unsigned sid,
                             uint8_t periph, uint8_t mask);

#endif
