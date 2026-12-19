/*
 * Qualcomm DRAM subsystem (SAR2130P)
 *
 * Memory controller, PHY, last level cache (LLCC) and the registers of the
 * microcontroller in charge of frequency changes (SHRM), as seen by the boot
 * loader which brings up and trains the DRAM. None of this is documented; the
 * model follows the handshakes in Qualcomm's boot code.
 *
 * The DRAM itself needs no initialisation. What is modelled is
 *
 *  - the command sequencer of the controller, through which software accesses
 *    the mode registers of the LPDDR chips and thereby detects them;
 *  - request/acknowledge and busy bits;
 *  - PHY measurements. Duty cycles are ideal, the read strobe arrives with
 *    the delay of a typical chip.
 *  - the timing of data relative to the strobes. Software finds the best
 *    delays by accessing the DRAM with different settings; data lines whose
 *    timing is off return or store wrong bits. Reference voltages always fit.
 *
 * Other registers are storage.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/units.h"
#include "qapi/error.h"
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "hw/misc/qcom_ddrss.h"
#include "migration/vmstate.h"
#include "trace.h"

#define XO_HZ                   19200000

/* Time without errors until the DRAM is taken for trained */
#define EYES_GOOD_MS            10

/* Control block */
#define CTL_TIMER               0x00090     /* free-running, XO clock */
#define CTL_CLK_REQ             0x00150
#define SHRM_RESET              0x0e004
#define   RESET_ASSERTED        BIT(0)
#define SHRM_STATUS             0x0e008
#define   STATUS_WFI            BIT(4)
#define SHRM_MSG_SELECT         0x0e060     /* take messages from here */
#define SHRM_MSG_IRQ            0x0e064
#define SHRM_MSG                0x0e068
#define CTL_PLL_STATUS          0x28854
#define CTL_FREQ_REQ            0x29134
#define CTL_FREQ_DONE           0x29138
#define CTL_SEQ_CTL             0x3a000
#define CTL_SEQ_STATUS          0x3a250
#define   REQ                   BIT(0)
#define   ACK                   BIT(4)

/*
 * PHY. There are two byte lanes, with the same registers. Delays consist of
 * steps of two delay lines and of whole clock cycles.
 */
#define PHY_LANE(offset)        ((offset) & 0x2000)
#define PHY_TABLE_ENTRIES       10
#define PHY_TABLE(entry, word)  ((entry) * 0x184 + (word) * 4)
#define   PHY_TABLE_VREF        0x4d
#define PHY_TABLE_PERIOD(entry) (0x06704 + (entry) * 4) /* minimum, in ps */
#define PHY_LANE_VREF(lane, set) (0x05d04 + (lane) * 0x100 + (set) * 4)
#define LANE_WRITE_LEVEL        0x01e20
#define LANE_RCW_DELAY(set)     (0x01b2c + (set) * 4)
#define   DELAY_FINE(v)         extract32(v, 0, 4)
#define   DELAY_COARSE(v)       extract32(v, 8, 6)
#define   DELAY_FINE_PS         3
#define   DELAY_COARSE_PS       40
#define LANE_RCW_CYCLES(set)    (0x01e70 + (set) * 0x10)
#define   RCW_CYCLES(v)         extract32(v, 2, 2)
/* The fields of rank 0 in registers for both ranks */
#define LANE_READ_STROBE(set)   (0x01db0 + (set) * 8)
#define LANE_READ_STROBE_LIVE   0x01dc0     /* from the active set */
#define   READ_FINE(v)          extract32(v, 0, 5)
#define LANE_READ_DATA(i)       (0x01c6c - (i) * 0x20)
#define   READ_DATA_COARSE(v)   extract32(v, 8, 3)
#define LANE_WRITE_DATA(i, set) (0x01ae4 - (i) * 0x1c + (set) * 8)
#define   WRITE_FINE(v)         extract32(v, 0, 6)
#define LANE_WRITE_DUTY         0x01ae8     /* (i, set) as above */
#define LANE_RCW_STATUS         0x01f2c
#define   RCW_STROBE            BIT(12)     /* level when the gate opened */
#define PHY_CAL_DONE_A          0x05800
#define PHY_CAL_DONE_B          0x05820
#define PHY_CAL_DONE_C          0x05840
#define PHY_CAL_VALUE(done)     ((done) + 8)
#define   CAL_VALUE_IDEAL       0x200       /* middle of the 10 bit range */
#define PHY_IO_CAL_STATUS       0x05870
#define PHY_PLL_CTL             0x05900
#define   GPLL_SEL_FORCE        BIT(15)
#define   GPLL_SEL              BIT(16)
#define   PLL_DIV(v)            extract32(v, 1, 2)
#define PHY_PERIOD              0x05904     /* of the next clock, in ps */
#define PHY_ACTIVE              0x05908
#define   ACTIVE_PLL            BIT(0)      /* PLL of the PHY */
#define   ACTIVE_REG_SET        BIT(1)      /* copy of the timing registers */
#define   ACTIVE_GPLL           BIT(5)      /* PLL of the clock controller */
#define PHY_PLL_STATUS          0x05a70
#define   PLL_LOCKED            BIT(18)

/* Memory controller */
#define MC_LOAD                 0x00020     /* in each of the pages 0 to 9 */
#define MC_STATUS               0x00400
#define   STATUS_IDLE           BIT(30)
#define MC_RANK_STATUS          0x00404
#define   RANK_IN_SELF_REFRESH  0x110       /* shifted by the rank */
#define MC_QUEUE_STATUS         0x00418
#define   QUEUE_EMPTY           BIT(0)
#define MC_INIT_DFI             0x04000
#define MC_INIT_DRAM            0x04004
#define MC_SELF_REFRESH_EXIT    0x05328
#define MC_CMD(n)               (0x05700 + (n) * 8)
#define MC_CMD_MASK             0x05800
#define MC_CMD_TRIGGER          0x05804
#define MC_SELF_REFRESH_ENTER   0x05810
#define MC_MRR_TIMEOUT          0x05840     /* bit 4 * rank */
#define MC_MRR_DATA(rank)       (0x05844 + (rank) * 4)
#define MC_POWER_STATUS0        0x05b08
#define MC_POWER_STATUS1        0x05b18
#define MC_POWER_STATUS2        0x05b34
#define MC_REFRESH_STATUS       0x06400
#define MC_CLKGATE_STATUS       0x06420
#define MC_TRAINING_BUSY        0x08070
#define MC_TRAINING_DONE        0x0802c
#define   TRAINING_DONE_ALL     0x1f

/* Commands of the sequencer */
#define CMD_OP(c)               extract32(c, 0, 10)
#define   OP_MRR                0x070
#define   OP_MRW                0x074
#define   OP_MPC_START_OSC      0x094
#define CMD_RANKS(c)            extract32(c, 12, 2)
#define CMD_MR(c)               extract32(c, 16, 8)
#define CMD_MR_DATA(c)          extract32(c, 24, 8)

/* LLCC. Each bit of the request registers is for one slice of the RAM. */
#define LLCC_CSR_STATUS0        0x23308
#define LLCC_CSR_STATUS1        0x23318
#define LLCC_RAM_ON0            0xf000c
#define LLCC_RAM_ON1            0xf0014
#define LLCC_RAM_OFF0           0xf001c
#define LLCC_RAM_OFF1           0xf0020
#define LLCC_RAM_STATUS         0xf0054     /* 4 registers */
/* Cleaning of the cache, which is always clean here */
#define LLCC_CLEAN              0x23330
#define   CLEAN_START           BIT(16)
#define LLCC_CLEAN_STATUS       0x2358c
#define   CLEAN_DONE            BIT(3)
/* Stops requests to the cache */
#define LLCC_HALT               0x420b0
#define LLCC_HALT_STATUS        0x42040
#define   HALT_PIPES            0x111
#define LLCC_HALT_IDLE          0x42104
#define   HALT_IDLE             BIT(16)
#define LLCC_QUEUE_STATUS0      0x60050
#define   QUEUE_WRITE_EMPTY     BIT(11)
#define LLCC_QUEUE_STATUS1      0x60058
#define   QUEUE_READ_EMPTY      BIT(28)
/*
 * Power of the cache RAMs: registers with the ways to turn on or off, and a
 * power state (4 bits) for each RAM of a way.
 */
#define LLCC_DATA_POWER         0x5302c
#define LLCC_TAG_POWER          0x4c028
#define   POWER_OFF             BIT(0)
#define   POWER_ON              BIT(1)
#define LLCC_DATA_OFF           0x53060     /* 4 registers, 4 bits per way */
#define LLCC_DATA_ON            0x53070
#define LLCC_DATA_STATUS        0x521b0     /* 16 registers, 4 RAMs per way */
#define LLCC_TAG_OFF            0x4c140     /* 4 registers, 4 times the same */
#define LLCC_TAG_OTHER_OFF      0x4c150
#define LLCC_TAG_ON             0x4c160
#define LLCC_TAG_OTHER_ON       0x4c170
#define LLCC_TAG_STATUS         0x4c180     /* 4 times 4 registers */
#define LLCC_TAG_OTHER_STATUS   0x4c1c0     /* 3 registers */
#define   POWER_STATE_OFF       0xd
#define LLCC_INIT_STATUS        0x222408
#define   LLCC_INIT_DONE        BIT(28)

/* Delay from the clock to the read strobe. LPDDR4X allows 1500 to 3500 ps. */
#define DRAM_TDQSCK_PS          2000
/* Delay from write strobe to data inside the DRAM, from 200 to 800 ps */
#define DRAM_TDQS2DQ_PS         400

/* Mode registers for identification */
#define MR_VENDOR               5
#define   VENDOR_MICRON         0xff
#define MR_REVISION1            6
#define MR_REVISION2            7
#define MR_DENSITY              8
#define MR_OSC_COUNT_LSB        18
#define MR_OSC_COUNT_MSB        19
#define MR_OSC_RUN_TIME         23
#define MR_ROW_HAMMER           24
#define   UNLIMITED_MAC         BIT(3)      /* needs no mitigation */

static uint32_t ddrss_ctl_read(QcomDdrssState *s, hwaddr offset)
{
    uint32_t value = s->block[DDRSS_CTL].regs[offset / 4];

    switch (offset) {
    case CTL_TIMER:
        return muldiv64(qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL), XO_HZ,
                        NANOSECONDS_PER_SECOND);
    case CTL_CLK_REQ:
    case CTL_FREQ_REQ:
        return (value & ~ACK) | (value & REQ ? ACK : 0);
    case CTL_FREQ_DONE:
        return value | ACK;
    case SHRM_STATUS:
        return s->shrm_wfi ? STATUS_WFI : 0;
    case CTL_PLL_STATUS:
        return value & ~3;
    case CTL_SEQ_CTL:
    case CTL_SEQ_STATUS:
        return value & ~1;
    default:
        return value;
    }
}

static void ddrss_update_eyes(QcomDdrssState *s);

/*
 * There are two copies of PLLs and timing registers. Frequency changes
 * alternate between them, so that one can be prepared while the other is in
 * use.
 */
/*
 * For each of ten ranges of clock periods, a table contains the values of
 * registers which depend on the frequency, such as trained delays.
 */
static void phy_load_table(QcomDdrssState *s, unsigned set)
{
    static const struct {
        uint8_t word;
        uint8_t set_stride;
        uint16_t reg;
        uint8_t count;          /* of data lines, others at lower addresses */
        uint8_t reg_stride;
    } map[] = {
        { 0x1d, 8, LANE_WRITE_DATA(0, 0), 10, 0x1c },
        { 0x1e, 8, LANE_WRITE_DUTY, 10, 0x1c },
        { 0x22, 4, LANE_RCW_DELAY(0), 1 },
        { 0x41, 8, LANE_READ_STROBE(0), 1 },
        { 0x43, 0x10, LANE_WRITE_LEVEL, 1 },
        { 0x44, 0x10, LANE_WRITE_LEVEL + 4, 1 },
        { 0x47, 0x10, LANE_RCW_CYCLES(0), 1 },
    };
    uint32_t *regs = s->block[DDRSS_PHY].regs;
    uint32_t period = extract32(regs[PHY_PERIOD / 4], 0, 24);
    unsigned entry = 0;

    while (entry < PHY_TABLE_ENTRIES - 1 &&
           period < regs[PHY_TABLE_PERIOD(entry) / 4]) {
        entry++;
    }
    for (unsigned l = 0; l < 2; l++) {
        uint32_t *lane = &regs[l * PHY_LANE(~0) / 4];

        for (unsigned i = 0; i < ARRAY_SIZE(map); i++) {
            for (unsigned n = 0; n < map[i].count; n++) {
                lane[(map[i].reg - n * map[i].reg_stride +
                      set * map[i].set_stride) / 4] =
                    lane[PHY_TABLE(entry, map[i].word - n * 2) / 4];
            }
        }
        regs[PHY_LANE_VREF(l, set) / 4] =
            lane[PHY_TABLE(entry, PHY_TABLE_VREF) / 4];
    }
    trace_qcom_ddrss_phy_table(period, entry);
}

static void ddrss_switch_frequency(QcomDdrssState *s)
{
    uint32_t *regs = s->block[DDRSS_PHY].regs;
    uint32_t ctl = regs[PHY_PLL_CTL / 4];
    uint32_t active = regs[PHY_ACTIVE / 4];

    active ^= ACTIVE_PLL | ACTIVE_REG_SET | ACTIVE_GPLL;
    if (ctl & GPLL_SEL_FORCE) {
        active &= ~ACTIVE_GPLL;
        active |= ctl & GPLL_SEL ? ACTIVE_GPLL : 0;
    }
    regs[PHY_ACTIVE / 4] = active;
    s->clock_ps = extract32(regs[PHY_PERIOD / 4], 0, 24);
    s->clock_div = PLL_DIV(ctl);
    phy_load_table(s, active & ACTIVE_REG_SET ? 1 : 0);
    ddrss_update_eyes(s);
}

static void ddrss_ctl_write(QcomDdrssState *s, hwaddr offset, uint32_t value)
{
    uint32_t *regs = s->block[DDRSS_CTL].regs;

    switch (offset) {
    case CTL_FREQ_DONE:
        if (value & REQ) {
            ddrss_switch_frequency(s);
        }
        break;
    case SHRM_RESET:
        qemu_set_irq(s->shrm_run, !(value & RESET_ASSERTED));
        break;
    case SHRM_MSG_SELECT:
    case SHRM_MSG_IRQ:
    case SHRM_MSG:
        if (regs[SHRM_MSG_SELECT / 4] & 1) {
            qcom_shrm_set_message(&s->shrm, regs[SHRM_MSG / 4]);
        }
        qemu_set_irq(s->shrm_msg_irq, regs[SHRM_MSG_SELECT / 4] &
                                      regs[SHRM_MSG_IRQ / 4] & 1);
        break;
    }
}

static void ddrss_shrm_wfi(void *opaque, int n, int level)
{
    QcomDdrssState *s = opaque;

    s->shrm_wfi = level;
}

/*
 * Training of the gate for the read strobe: was the strobe high already when
 * the gate opened with the programmed delay?
 */
static uint32_t phy_rcw_status(QcomDdrssState *s, unsigned lane)
{
    const uint32_t *regs = s->block[DDRSS_PHY].regs;
    unsigned set = regs[PHY_ACTIVE / 4] & ACTIVE_REG_SET ? 1 : 0;
    uint32_t delay = regs[(lane + LANE_RCW_DELAY(set)) / 4];
    uint32_t cycles = RCW_CYCLES(regs[(lane + LANE_RCW_CYCLES(set)) / 4]);
    uint64_t ps;

    if (s->clock_div == 2) {
        cycles *= 2;
    }
    ps = DELAY_COARSE(delay) * DELAY_COARSE_PS +
         DELAY_FINE(delay) * DELAY_FINE_PS + (uint64_t)cycles * s->clock_ps;
    return ps >= DRAM_TDQSCK_PS ? RCW_STROBE : 0;
}

static bool eye_open(int position, int ui)
{
    /* Setup and hold time take an eighth of the eye each */
    return position > ui / 8 && position < ui - ui / 8;
}

/*
 * Find out which data lines get sampled correctly with the current delays.
 * The eye of a data line is as long as half a clock cycle (the unit interval,
 * UI) and starts with the strobe. The DRAM delays write strobes internally.
 */
static void ddrss_update_eyes(QcomDdrssState *s)
{
    /* Data lines are not connected in order. The same index for both lanes. */
    static const uint8_t line[2][8] = {
        { 6, 8, 4, 5, 1, 3, 0, 7 },
        { 6, 4, 8, 5, 3, 1, 0, 7 },
    };
    const uint32_t *regs = s->block[DDRSS_PHY].regs;
    unsigned set = regs[PHY_ACTIVE / 4] & ACTIVE_REG_SET ? 1 : 0;
    int ui = s->clock_ps / 2;
    uint16_t read_errors = 0, write_errors = 0;

    for (unsigned l = 0; l < 2; l++) {
        const uint32_t *lane = &regs[l * PHY_LANE(~0) / 4];
        uint32_t strobe = lane[LANE_READ_STROBE(set) / 4];
        int strobe_ps = DELAY_COARSE(strobe) * DELAY_COARSE_PS +
                        READ_FINE(strobe) * DELAY_FINE_PS;

        for (unsigned i = 0; i < 8; i++) {
            uint32_t rd = lane[LANE_READ_DATA(line[l][i]) / 4];
            uint32_t wr = lane[LANE_WRITE_DATA(line[l][i], set) / 4];
            int rd_ps = READ_DATA_COARSE(rd) * DELAY_COARSE_PS +
                        READ_FINE(rd) * DELAY_FINE_PS;
            int wr_ps = DELAY_COARSE(wr) * DELAY_COARSE_PS +
                        WRITE_FINE(wr) * DELAY_FINE_PS;

            if (!eye_open(strobe_ps - rd_ps, ui)) {
                read_errors |= 1 << (l * 8 + i);
            }
            if (!eye_open(DRAM_TDQS2DQ_PS + ui / 2 - wr_ps, ui)) {
                write_errors |= 1 << (l * 8 + i);
            }
        }
    }

    if (read_errors == s->read_errors && write_errors == s->write_errors) {
        return;
    }
    trace_qcom_ddrss_eyes(s->clock_ps, read_errors, write_errors);
    s->read_errors = read_errors;
    s->write_errors = write_errors;
    if (read_errors || write_errors) {
        timer_del(s->eyes_timer);
        memory_region_set_enabled(&s->bad_dram, true);
    } else {
        /* Not right away, as this is expensive and training not finished */
        timer_mod(s->eyes_timer,
                  qemu_clock_get_ms(QEMU_CLOCK_VIRTUAL) + EYES_GOOD_MS);
    }
}

static void ddrss_eyes_good(void *opaque)
{
    QcomDdrssState *s = opaque;

    memory_region_set_enabled(&s->bad_dram, false);
}

/* Errors for each data line repeated for the size of an access */
static uint64_t bad_dram_errors(uint16_t errors, hwaddr offset, unsigned size)
{
    uint64_t mask = errors * 0x0001000100010001ull;

    return extract64(ror64(mask, (offset & 1) * 8), 0, size * 8);
}

static uint64_t bad_dram_read(void *opaque, hwaddr offset, unsigned size)
{
    QcomDdrssState *s = opaque;
    uint8_t *ram = memory_region_get_ram_ptr(s->dram);

    return ldn_le_p(ram + offset, size) ^
           bad_dram_errors(s->read_errors, offset, size);
}

static void bad_dram_write(void *opaque, hwaddr offset, uint64_t value,
                           unsigned size)
{
    QcomDdrssState *s = opaque;
    uint8_t *ram = memory_region_get_ram_ptr(s->dram);

    stn_le_p(ram + offset, size,
             value ^ bad_dram_errors(s->write_errors, offset, size));
    memory_region_set_dirty(s->dram, offset, size);
}

static const MemoryRegionOps bad_dram_ops = {
    .read = bad_dram_read,
    .write = bad_dram_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

static void ddrss_phy_write(QcomDdrssState *s, hwaddr offset, uint32_t value)
{
    switch (offset & ~PHY_LANE(~0)) {
    case LANE_READ_DATA(8) ... LANE_READ_DATA(0):
    case LANE_READ_STROBE(0) ... LANE_READ_STROBE(1):
    case LANE_WRITE_DATA(8, 0) ... LANE_WRITE_DATA(0, 1):
        ddrss_update_eyes(s);
        break;
    }
}

static uint32_t ddrss_phy_read(QcomDdrssState *s, hwaddr offset)
{
    uint32_t value = s->block[DDRSS_PHY].regs[offset / 4];
    unsigned set;

    switch (offset) {
    case PHY_CAL_DONE_A:
    case PHY_CAL_DONE_B:
    case PHY_CAL_DONE_C:
    case PHY_IO_CAL_STATUS:
        return 1;
    case PHY_CAL_VALUE(PHY_CAL_DONE_A):
    case PHY_CAL_VALUE(PHY_CAL_DONE_B):
    case PHY_CAL_VALUE(PHY_CAL_DONE_C):
        return CAL_VALUE_IDEAL;
    case PHY_PLL_STATUS:
        return value | PLL_LOCKED;
    case LANE_READ_STROBE_LIVE:
    case LANE_READ_STROBE_LIVE + PHY_LANE(~0):
        set = s->block[DDRSS_PHY].regs[PHY_ACTIVE / 4] & ACTIVE_REG_SET ? 1 : 0;
        offset = PHY_LANE(offset) + LANE_READ_STROBE(set);
        return s->block[DDRSS_PHY].regs[offset / 4];
    case LANE_RCW_STATUS:
    case LANE_RCW_STATUS + PHY_LANE(~0):
        return (value & ~RCW_STROBE) | phy_rcw_status(s, PHY_LANE(offset));
    default:
        return value;
    }
}

static uint32_t ddrss_mc_read(QcomDdrssState *s, hwaddr offset)
{
    uint32_t value = s->block[DDRSS_MC].regs[offset / 4];

    switch (offset) {
    case MC_STATUS:
        return value | STATUS_IDLE;
    case MC_QUEUE_STATUS:
        return value | QUEUE_EMPTY;
    case MC_TRAINING_DONE:
        return value | TRAINING_DONE_ALL;
    case MC_INIT_DFI:
    case MC_INIT_DRAM:
    case MC_CMD_TRIGGER:
        return value & ~1;
    case MC_POWER_STATUS0:
    case MC_POWER_STATUS1:
    case MC_POWER_STATUS2:
    case MC_REFRESH_STATUS:
    case MC_CLKGATE_STATUS:
    case MC_TRAINING_BUSY:
        return 0;
    }
    if (offset < 0xa000 && offset % 0x1000 == MC_LOAD) {
        return value & ~1;
    }
    return value;
}

/* Get power states of some RAMs, from @first on */
static uint32_t llcc_power_status(uint32_t ram_on, unsigned first,
                                  unsigned count)
{
    uint32_t value = 0;

    for (unsigned i = 0; i < 8; i++) {
        unsigned ram = first + i * count / 8;

        if (!extract32(ram_on, ram, 1)) {
            value |= POWER_STATE_OFF << (i * 4);
        }
    }
    return value;
}

/* Data RAM requests have 4 bits for each way, only one is used here */
static uint32_t llcc_data_ways(const uint32_t *regs)
{
    uint32_t ways = 0;

    for (unsigned i = 0; i < 32; i++) {
        ways |= extract32(regs[i / 8], i % 8 * 4, 1) << i;
    }
    return ways;
}

static uint32_t ddrss_llcc_read(QcomDdrssState *s, hwaddr offset)
{
    uint32_t value = s->block[DDRSS_LLCC].regs[offset / 4];

    switch (offset) {
    case LLCC_CSR_STATUS0:
    case LLCC_CSR_STATUS1:
        return value & ~BIT(1);
    case LLCC_CLEAN_STATUS:
        return s->llcc_clean_done ? value | CLEAN_DONE : value & ~CLEAN_DONE;
    case LLCC_HALT_STATUS:
        return s->block[DDRSS_LLCC].regs[LLCC_HALT / 4] & 1 ? HALT_PIPES : 0;
    case LLCC_HALT_IDLE:
        return value | HALT_IDLE;
    case LLCC_QUEUE_STATUS0:
        return value | QUEUE_WRITE_EMPTY;
    case LLCC_QUEUE_STATUS1:
        return value | QUEUE_READ_EMPTY;
    case LLCC_DATA_STATUS ... LLCC_DATA_STATUS + 0x3f:
        return llcc_power_status(s->llcc_data_on,
                                 (offset - LLCC_DATA_STATUS) / 4 * 2, 2);
    case LLCC_TAG_STATUS ... LLCC_TAG_STATUS + 0x3f:
        return llcc_power_status(s->llcc_tag_on, offset / 4 % 4 * 8, 8);
    case LLCC_TAG_OTHER_STATUS ... LLCC_TAG_OTHER_STATUS + 0xb:
        value = llcc_power_status(s->llcc_tag_other_on,
                                  (offset - LLCC_TAG_OTHER_STATUS) / 4 * 8, 8);
        /* There are only 19 */
        return offset == LLCC_TAG_OTHER_STATUS + 8 ? value & 0xfff : value;
    case LLCC_INIT_STATUS:
        return value | LLCC_INIT_DONE;
    case LLCC_RAM_STATUS ... LLCC_RAM_STATUS + 0xf:
        value = 0;
        for (unsigned i = 0; i < 16; i++) {
            unsigned slice = (offset - LLCC_RAM_STATUS) / 4 * 16 + i;

            value |= extract64(s->llcc_ram_on, slice, 1) << (i * 2 + 1);
        }
        return value;
    default:
        return value;
    }
}

/*
 * The interval oscillator of the DRAM counts round trips through a replica of
 * the delay from strobe to data, for a number of clock cycles.
 */
static uint16_t dram_run_oscillator(QcomDdrssState *s, unsigned rank)
{
    uint8_t time = s->mr[rank][MR_OSC_RUN_TIME];
    unsigned cycles = time & 0xc0 ? 1024 << (time >> 6) : time * 16;

    return MIN((uint64_t)cycles * s->clock_ps / (2 * DRAM_TDQS2DQ_PS),
               UINT16_MAX);
}

static void mc_run_command(QcomDdrssState *s, uint32_t cmd)
{
    uint32_t *regs = s->block[DDRSS_MC].regs;
    unsigned mr = CMD_MR(cmd);
    uint16_t count;

    trace_qcom_ddrss_command(CMD_OP(cmd), CMD_RANKS(cmd), mr,
                             CMD_MR_DATA(cmd));
    for (unsigned rank = 0; rank < DDRSS_NUM_RANKS; rank++) {
        if (!(CMD_RANKS(cmd) & (1 << rank))) {
            continue;
        }
        switch (CMD_OP(cmd)) {
        case OP_MRR:
            /* The density is 0 if there is no such rank */
            if (s->mr[rank][MR_VENDOR]) {
                regs[MC_MRR_TIMEOUT / 4] &= ~(1 << (4 * rank));
                regs[MC_MRR_DATA(rank) / 4] = s->mr[rank][mr];
            } else {
                regs[MC_MRR_TIMEOUT / 4] |= 1 << (4 * rank);
                regs[MC_MRR_DATA(rank) / 4] = 0;
            }
            break;
        case OP_MRW:
            switch (mr) {
            case MR_VENDOR ... MR_DENSITY:
            case MR_OSC_COUNT_LSB:
            case MR_OSC_COUNT_MSB:
            case MR_ROW_HAMMER:
                /* Read-only */
                break;
            default:
                s->mr[rank][mr] = CMD_MR_DATA(cmd);
                break;
            }
            break;
        case OP_MPC_START_OSC:
            count = dram_run_oscillator(s, rank);
            s->mr[rank][MR_OSC_COUNT_LSB] = count;
            s->mr[rank][MR_OSC_COUNT_MSB] = count >> 8;
            break;
        }
    }
}

static void ddrss_mc_write(QcomDdrssState *s, hwaddr offset, uint32_t value)
{
    uint32_t *regs = s->block[DDRSS_MC].regs;

    switch (offset) {
    case MC_CMD_TRIGGER:
        for (unsigned i = 0; (value & 1) && i < 32; i++) {
            if (regs[MC_CMD_MASK / 4] & (1u << i)) {
                mc_run_command(s, regs[MC_CMD(i) / 4]);
            }
        }
        break;
    case MC_SELF_REFRESH_ENTER:
        for (unsigned rank = 0; rank < DDRSS_NUM_RANKS; rank++) {
            if (value & (1 << rank)) {
                regs[MC_RANK_STATUS / 4] |= RANK_IN_SELF_REFRESH << rank;
            }
        }
        break;
    case MC_SELF_REFRESH_EXIT:
        for (unsigned rank = 0; rank < DDRSS_NUM_RANKS; rank++) {
            if (!(value & (1 << rank))) {
                regs[MC_RANK_STATUS / 4] &= ~(RANK_IN_SELF_REFRESH << rank);
            }
        }
        break;
    }
}

static void ddrss_llcc_write(QcomDdrssState *s, hwaddr offset, uint32_t value)
{
    const uint32_t *regs = s->block[DDRSS_LLCC].regs;

    switch (offset) {
    case LLCC_CLEAN:
        if (value & CLEAN_START) {
            s->llcc_clean_done = true;
        }
        break;
    case LLCC_DATA_POWER:
        if (value & POWER_OFF) {
            s->llcc_data_on &= ~llcc_data_ways(&regs[LLCC_DATA_OFF / 4]);
        }
        if (value & POWER_ON) {
            s->llcc_data_on |= llcc_data_ways(&regs[LLCC_DATA_ON / 4]);
        }
        break;
    case LLCC_TAG_POWER:
        if (value & POWER_OFF) {
            s->llcc_tag_on &= ~regs[LLCC_TAG_OFF / 4];
            s->llcc_tag_other_on &= ~regs[LLCC_TAG_OTHER_OFF / 4];
        }
        if (value & POWER_ON) {
            s->llcc_tag_on |= regs[LLCC_TAG_ON / 4];
            s->llcc_tag_other_on |= regs[LLCC_TAG_OTHER_ON / 4];
        }
        break;
    case LLCC_RAM_ON0:
        s->llcc_ram_on |= value;
        break;
    case LLCC_RAM_ON1:
        s->llcc_ram_on |= (uint64_t)value << 32;
        break;
    case LLCC_RAM_OFF0:
        s->llcc_ram_on &= ~(uint64_t)value;
        break;
    case LLCC_RAM_OFF1:
        s->llcc_ram_on &= ~((uint64_t)value << 32);
        break;
    }
}

static uint32_t (* const ddrss_read[])(QcomDdrssState *, hwaddr) = {
    [DDRSS_CTL] = ddrss_ctl_read,
    [DDRSS_PHY] = ddrss_phy_read,
    [DDRSS_MC] = ddrss_mc_read,
    [DDRSS_LLCC] = ddrss_llcc_read,
};

static void (* const ddrss_write[])(QcomDdrssState *, hwaddr, uint32_t) = {
    [DDRSS_CTL] = ddrss_ctl_write,
    [DDRSS_PHY] = ddrss_phy_write,
    [DDRSS_MC] = ddrss_mc_write,
    [DDRSS_LLCC] = ddrss_llcc_write,
};

static const char * const ddrss_block_names[] = {
    [DDRSS_CTL] = "ddrss.ctl",
    [DDRSS_PHY] = "ddrss.phy",
    [DDRSS_MC] = "ddrss.mc",
    [DDRSS_LLCC] = "ddrss.llcc",
};

static const uint32_t ddrss_block_sizes[] = {
    [DDRSS_CTL] = DDRSS_CTL_SIZE,
    [DDRSS_PHY] = DDRSS_PHY_SIZE,
    [DDRSS_MC] = DDRSS_MC_SIZE,
    [DDRSS_LLCC] = DDRSS_LLCC_SIZE,
};

#define DDRSS_BLOCK_OPS(name, index)                                          \
static uint64_t name##_mmio_read(void *opaque, hwaddr offset,               \
                                 unsigned size)                               \
{                                                                             \
    QcomDdrssState *s = opaque;                                               \
    uint32_t value = ddrss_read[index](s, offset);                            \
                                                                              \
    trace_qcom_ddrss_read(ddrss_block_names[index], offset, value);           \
    return value;                                                             \
}                                                                             \
                                                                              \
static void name##_mmio_write(void *opaque, hwaddr offset, uint64_t value,   \
                              unsigned size)                                  \
{                                                                             \
    QcomDdrssState *s = opaque;                                               \
                                                                              \
    trace_qcom_ddrss_write(ddrss_block_names[index], offset, value);          \
    s->block[index].regs[offset / 4] = value;                                 \
    if (ddrss_write[index]) {                                                 \
        ddrss_write[index](s, offset, value);                                 \
    }                                                                         \
}                                                                             \
                                                                              \
static const MemoryRegionOps name##_ops = {                                   \
    .read = name##_mmio_read,                                                 \
    .write = name##_mmio_write,                                               \
    .endianness = DEVICE_LITTLE_ENDIAN,                                       \
    .impl = { .min_access_size = 4, .max_access_size = 4 },                   \
    .valid = { .min_access_size = 4, .max_access_size = 8 },                  \
}

DDRSS_BLOCK_OPS(ddrss_ctl, DDRSS_CTL);
DDRSS_BLOCK_OPS(ddrss_phy, DDRSS_PHY);
DDRSS_BLOCK_OPS(ddrss_mc, DDRSS_MC);
DDRSS_BLOCK_OPS(ddrss_llcc, DDRSS_LLCC);

static const MemoryRegionOps * const ddrss_ops[] = {
    [DDRSS_CTL] = &ddrss_ctl_ops,
    [DDRSS_PHY] = &ddrss_phy_ops,
    [DDRSS_MC] = &ddrss_mc_ops,
    [DDRSS_LLCC] = &ddrss_llcc_ops,
};

/*
 * Density field of MR8 for the size of a rank. The SoC has a single channel of
 * 16 bits, so a rank is one die.
 */
static int ddrss_density(uint64_t rank_size)
{
    static const uint16_t density_mbit[] = {
        2048, 3072, 4096, 6144, 8192, 12288, 16384, 24576, 32768,
    };

    for (int i = 0; i < ARRAY_SIZE(density_mbit); i++) {
        if (rank_size == density_mbit[i] * (MiB / 8)) {
            return i;
        }
    }
    return -1;
}

static void ddrss_reset(DeviceState *dev)
{
    QcomDdrssState *s = QCOM_DDRSS(dev);

    for (unsigned i = 0; i < DDRSS_NUM_BLOCKS; i++) {
        memset(s->block[i].regs, 0, s->block[i].size);
    }
    memset(s->mr, 0, sizeof(s->mr));
    s->llcc_ram_on = 0;
    s->llcc_data_on = 0;
    s->llcc_tag_on = 0;
    s->llcc_tag_other_on = 0;
    s->llcc_clean_done = false;
    s->shrm_wfi = false;
    s->clock_ps = 0;
    s->clock_div = 0;
    s->read_errors = 0;
    s->write_errors = 0;
    timer_del(s->eyes_timer);
    memory_region_set_enabled(&s->bad_dram, false);
    s->block[DDRSS_CTL].regs[SHRM_RESET / 4] = RESET_ASSERTED;

    /* A single rank */
    s->mr[0][MR_VENDOR] = VENDOR_MICRON;
    s->mr[0][MR_DENSITY] =
        ddrss_density(memory_region_size(s->dram)) << 2;
    s->mr[0][MR_ROW_HAMMER] = UNLIMITED_MAC;
}

static void ddrss_realize(DeviceState *dev, Error **errp)
{
    QcomDdrssState *s = QCOM_DDRSS(dev);

    if (!s->dram) {
        error_setg(errp, "dram link not set");
        return;
    }
    if (ddrss_density(memory_region_size(s->dram)) < 0) {
        error_setg(errp, "no LPDDR configuration has this RAM size");
        return;
    }
    memory_region_init_io(&s->bad_dram, OBJECT(dev), &bad_dram_ops, s,
                          "ddrss.bad-dram", memory_region_size(s->dram));
    memory_region_set_enabled(&s->bad_dram, false);
    memory_region_add_subregion_overlap(s->shrm.memory, s->dram_base,
                                        &s->bad_dram, 1);
    if (!sysbus_realize(SYS_BUS_DEVICE(&s->shrm), errp)) {
        return;
    }
    s->shrm_run = qdev_get_gpio_in_named(DEVICE(&s->shrm), "run", 0);
    s->shrm_msg_irq = qdev_get_gpio_in(DEVICE(&s->shrm), SHRM_IRQ_IPI);
    qdev_connect_gpio_out_named(DEVICE(&s->shrm), "wfi", 0,
                                qdev_get_gpio_in_named(dev, "shrm-wfi", 0));
}

static void ddrss_init(Object *obj)
{
    QcomDdrssState *s = QCOM_DDRSS(obj);

    for (unsigned i = 0; i < DDRSS_NUM_BLOCKS; i++) {
        QcomDdrssBlock *b = &s->block[i];

        b->size = ddrss_block_sizes[i];
        b->regs = g_malloc0(b->size);
        memory_region_init_io(&b->iomem, obj, ddrss_ops[i], s,
                              ddrss_block_names[i], b->size);
        sysbus_init_mmio(SYS_BUS_DEVICE(obj), &b->iomem);
    }

    object_initialize_child(obj, "shrm", &s->shrm, TYPE_QCOM_SHRM);
    object_property_add_alias(obj, "memory", OBJECT(&s->shrm), "memory");
    object_property_add_alias(obj, "shrm-code", OBJECT(&s->shrm), "code");
    object_property_add_alias(obj, "shrm-data", OBJECT(&s->shrm), "data");
    qdev_init_gpio_in_named(DEVICE(obj), ddrss_shrm_wfi, "shrm-wfi", 1);
    s->eyes_timer = timer_new_ms(QEMU_CLOCK_VIRTUAL, ddrss_eyes_good, s);
}

static void ddrss_finalize(Object *obj)
{
    QcomDdrssState *s = QCOM_DDRSS(obj);

    timer_free(s->eyes_timer);
    for (unsigned i = 0; i < DDRSS_NUM_BLOCKS; i++) {
        g_free(s->block[i].regs);
    }
}

static const VMStateDescription vmstate_ddrss_block = {
    .name = "qcom-ddrss/block",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_VBUFFER_UINT32(regs, QcomDdrssBlock, 1, NULL, size),
        VMSTATE_END_OF_LIST()
    },
};

static int ddrss_post_load(void *opaque, int version_id)
{
    QcomDdrssState *s = opaque;

    memory_region_set_enabled(&s->bad_dram, s->read_errors ||
                              s->write_errors || timer_pending(s->eyes_timer));
    return 0;
}

static const VMStateDescription vmstate_ddrss = {
    .name = TYPE_QCOM_DDRSS,
    .version_id = 1,
    .minimum_version_id = 1,
    .post_load = ddrss_post_load,
    .fields = (const VMStateField[]) {
        VMSTATE_STRUCT_ARRAY(block, QcomDdrssState, DDRSS_NUM_BLOCKS, 1,
                             vmstate_ddrss_block, QcomDdrssBlock),
        VMSTATE_UINT8_2DARRAY(mr, QcomDdrssState, DDRSS_NUM_RANKS, 256),
        VMSTATE_UINT64(llcc_ram_on, QcomDdrssState),
        VMSTATE_UINT32(llcc_data_on, QcomDdrssState),
        VMSTATE_UINT32(llcc_tag_on, QcomDdrssState),
        VMSTATE_UINT32(llcc_tag_other_on, QcomDdrssState),
        VMSTATE_BOOL(llcc_clean_done, QcomDdrssState),
        VMSTATE_BOOL(shrm_wfi, QcomDdrssState),
        VMSTATE_UINT32(clock_ps, QcomDdrssState),
        VMSTATE_UINT8(clock_div, QcomDdrssState),
        VMSTATE_UINT16(read_errors, QcomDdrssState),
        VMSTATE_UINT16(write_errors, QcomDdrssState),
        VMSTATE_TIMER_PTR(eyes_timer, QcomDdrssState),
        VMSTATE_END_OF_LIST()
    },
};

static const Property ddrss_properties[] = {
    DEFINE_PROP_LINK("dram", QcomDdrssState, dram, TYPE_MEMORY_REGION,
                     MemoryRegion *),
    DEFINE_PROP_UINT64("dram-base", QcomDdrssState, dram_base, 0x80000000),
};

static void ddrss_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->desc = "Qualcomm DRAM subsystem";
    dc->realize = ddrss_realize;
    dc->vmsd = &vmstate_ddrss;
    device_class_set_legacy_reset(dc, ddrss_reset);
    device_class_set_props(dc, ddrss_properties);
}

static const TypeInfo ddrss_types[] = {
    {
        .name = TYPE_QCOM_DDRSS,
        .parent = TYPE_SYS_BUS_DEVICE,
        .instance_size = sizeof(QcomDdrssState),
        .instance_init = ddrss_init,
        .instance_finalize = ddrss_finalize,
        .class_init = ddrss_class_init,
    },
};
DEFINE_TYPES(ddrss_types)
